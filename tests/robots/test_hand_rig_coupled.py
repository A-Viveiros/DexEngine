"""Hand rig builder (dexengine/robots/hand_rig.py) with a coupled hand (Inspire F1), and the upstream hands unchanged.

Builds the rigs with the real builder into a temporary folder. No GPU and no Isaac Sim, but it needs the vendor files,
which are git-ignored: the F1 staged by ``scripts/anvil/stage_inspire_f1.sh`` and the upstream hands fetched by
``python -m dexengine.robots.vendor fetch``. Each test is skipped, naming the missing file, when they are absent.
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import Final

import mujoco
import numpy as np
import pytest

from dexengine.core import paths as P
from dexengine.core.hands import HAND_REGISTRY
from dexengine.core.layout import registry as R
from dexengine.retarget.ik.__main__ import H_STEP
from dexengine.retarget.ik.model import Tracked, _configure_ik_spec
from dexengine.robots.rig.sites import load_specs, vendor_of, vendor_paths

REPO: Final[Path] = Path(__file__).resolve().parents[2]
HAND_RIG: Final[Path] = REPO / "dexengine" / "robots" / "hand_rig.py"
SIDES: Final[tuple[str, ...]] = ("right", "left")
FINGERS: Final[tuple[str, ...]] = ("thumb", "index", "middle", "ring", "pinky")
#: Critério de correção 1 (plans/inspire-f1-dof.md): |coupled − ratio × motor| below this on every frame.
COUPLING_TOL_DEG: Final[float] = 0.5
F1: Final[str] = "inspire_f1"


def _skip_without_vendor_files(hand: str) -> None:
    """Skip the test when the hand's vendor URDF is not on this machine.

    Args:
        hand: HandSpec name.
    """
    vend = vendor_of(hand, load_specs())
    for side in SIDES:
        urdf, _ = vendor_paths(vend, side)
        if not Path(urdf).exists():
            how = "scripts/anvil/stage_inspire_f1.sh" if hand == F1 else "python -m dexengine.robots.vendor fetch"
            pytest.skip(f"{hand}: vendor URDF {urdf} is missing — run {how}")


def _build_rig(hand: str, root: Path) -> Path:
    """Build a hand's rig with the real builder into ``root`` and return its folder.

    Args:
        hand: HandSpec name.
        root: Folder that receives ``<rig name>/{right,left,bimanual}.xml``.

    Returns:
        The rig folder.
    """
    _skip_without_vendor_files(hand)
    run = subprocess.run(
        [sys.executable, str(HAND_RIG), hand, "--spider-root", str(root)],
        cwd=REPO,
        capture_output=True,
        text=True,
        check=False,
    )
    assert run.returncode == 0, f"hand_rig.py {hand} failed:\n{run.stdout}\n{run.stderr}"
    return root / vendor_of(hand, load_specs())["out"]


def _side(name: str, side: str) -> str:
    """HandSpec right-side joint name → the same joint on ``side``."""
    return name.replace("right_", f"{side}_", 1)


def _qadr(model: mujoco.MjModel, joint: str) -> int:
    """qpos address of a named joint."""
    return int(model.joint(joint).qposadr[0])


def _worst_coupling_deg(model: mujoco.MjModel, data: mujoco.MjData, side: str) -> float:
    """Largest |coupled − ratio × motor| (degrees) over the F1 coupled joints of ``side``."""
    spec = HAND_REGISTRY[F1]
    worst = 0.0
    for dep, ratio, src in zip(
        spec.coupled_joint_names_right, spec.coupling_ratios, spec.coupling_source_idx, strict=True
    ):
        q_dep = data.qpos[_qadr(model, _side(dep, side))]
        q_src = data.qpos[_qadr(model, _side(spec.finger_joint_names_right[src], side))]
        worst = max(worst, abs(q_dep - ratio * q_src))
    return math.degrees(worst)


@pytest.fixture(scope="module")
def f1_rig(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """The Inspire F1 rig, built once for this module."""
    return _build_rig(F1, tmp_path_factory.mktemp("rig"))


def test_f1_rig_counts(f1_rig: Path) -> None:
    """Per side: 6 virtual wrist + 12 finger joints, actuators on the wrist and the 6 motors only, 6 couplings."""
    spec = HAND_REGISTRY[F1]
    for side in SIDES:
        model = mujoco.MjModel.from_xml_path(str(f1_rig / f"{side}.xml"))
        actuated = [model.joint(model.actuator_trnid[a][0]).name for a in range(model.nu)][6:]
        assert model.njnt == 6 + len(spec.finger_joint_order_right)
        assert actuated == [_side(j, side) for j in spec.finger_joint_names_right]
        assert model.neq == len(spec.coupled_joint_names_right)
    bimanual = mujoco.MjModel.from_xml_path(str(f1_rig / "bimanual.xml"))
    assert bimanual.neq == 2 * len(spec.coupled_joint_names_right)


def test_f1_rig_couplings_match_the_spec(f1_rig: Path) -> None:
    """Each equality is coupled = ratio × its motor (offset 0), as HandSpec declares."""
    spec = HAND_REGISTRY[F1]
    for side in SIDES:
        model = mujoco.MjModel.from_xml_path(str(f1_rig / f"{side}.xml"))
        got = {
            model.joint(model.eq_obj1id[i]).name: (model.joint(model.eq_obj2id[i]).name, model.eq_data[i][:5])
            for i in range(model.neq)
        }
        for dep, ratio, src in zip(
            spec.coupled_joint_names_right, spec.coupling_ratios, spec.coupling_source_idx, strict=True
        ):
            motor, poly = got[_side(dep, side)]
            assert motor == _side(spec.finger_joint_names_right[src], side)
            np.testing.assert_allclose(poly, [0.0, ratio, 0.0, 0.0, 0.0])


def test_f1_coupled_joints_follow_their_motor_over_the_range(f1_rig: Path) -> None:
    """Motors driven by their actuators from 0 to 100 % of their range: every coupled joint stays at ratio × motor."""
    motors = HAND_REGISTRY[F1].finger_joint_names_right
    for side in SIDES:
        model = mujoco.MjModel.from_xml_path(str(f1_rig / f"{side}.xml"))
        for frac in (0.0, 0.5, 1.0):
            data = mujoco.MjData(model)
            for a in range(model.nu):
                j = model.actuator_trnid[a][0]
                is_motor = model.joint(j).name in {_side(m, side) for m in motors}
                data.ctrl[a] = frac * model.jnt_range[j][1] if is_motor else 0.0
            for _ in range(400):
                mujoco.mj_step(model, data)
            assert _worst_coupling_deg(model, data, side) < COUPLING_TOL_DEG, f"{side} at {frac:.0%}"


def test_f1_coupling_holds_when_the_ik_pulls_the_fingertips(f1_rig: Path) -> None:
    """DexEngine's IK model (palm weld + fingertip connects, step H_STEP) pulls the fingertips toward a posture the
    coupled hand cannot make (motors at their upper limit, distal joints at 0.3 × their ratio). The coupling holds."""
    spec = HAND_REGISTRY[F1]
    rig = f1_rig / "right.xml"
    plain = mujoco.MjModel.from_xml_path(str(rig))
    pose = mujoco.MjData(plain)
    for name in spec.finger_joint_names_right:
        pose.qpos[_qadr(plain, name)] = plain.jnt_range[plain.joint(name).id][1]
    for dep, ratio, src in zip(
        spec.coupled_joint_names_right, spec.coupling_ratios, spec.coupling_source_idx, strict=True
    ):
        pose.qpos[_qadr(plain, dep)] = 0.3 * ratio * pose.qpos[_qadr(plain, spec.finger_joint_names_right[src])]
    mujoco.mj_kinematics(plain, pose)

    tracked = [Tracked("right_palm", "palm", 0, "right")] + [
        Tracked(f"right_{f}_tip", "tip", 1 + k, "right", k) for k, f in enumerate(FINGERS)
    ]
    model = _configure_ik_spec(mujoco.MjSpec.from_file(str(rig)), tracked, H_STEP)
    data = mujoco.MjData(model)
    for i, tr in enumerate(tracked):
        mocap = model.body(f"ik_target_{i}_{tr.site}").mocapid[0]
        data.mocap_pos[mocap] = pose.site(tr.site).xpos
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, pose.site(tr.site).xmat)
        data.mocap_quat[mocap] = quat
    worst = 0.0
    for step in range(300):
        mujoco.mj_step(model, data)
        if step >= 30:
            worst = max(worst, _worst_coupling_deg(model, data, "right"))
    assert worst < COUPLING_TOL_DEG


@pytest.mark.parametrize("hand", sorted(R.RETARGET_HAND_ASSETS))
def test_rig_has_its_registered_hash(hand: str, tmp_path: Path) -> None:
    """A fresh rig has the hash registered for it: our builder changes are a no-op for the upstream hands, and the
    F1 rig is the one registered.

    Args:
        hand: A hand of layout.RETARGET_HAND_ASSETS.
        tmp_path: pytest's per-test folder.
    """
    rig = _build_rig(hand, tmp_path)
    assert P.data_layout.asset_hash(str(rig)) == R.RETARGET_HAND_ASSETS[hand].sha256_xml3
