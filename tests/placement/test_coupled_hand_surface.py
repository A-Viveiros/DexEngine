"""Anvil: finger ranges and geometry for hand tilt near the table (step 2e)."""

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Final

import mujoco as mj
import numpy as np
import pytest

from dexengine.core.errors import InputMissingError
from dexengine.core.hands import HAND_REGISTRY
from dexengine.placement.collision import hand_surface as surface
from dexengine.placement.repair import wrist_shift

F1: Final[str] = "inspire_f1"
ROBOTS: Final[Path] = Path(__file__).resolve().parents[2] / "assets/robots"


@pytest.mark.parametrize("hand", ["dg5f_s", "sharpa_wave", "wuji2", "xhand_pro"])
def test_uncoupled_order(hand: str) -> None:
    """Keep the original motor order on both sides."""
    spec = HAND_REGISTRY[hand]
    assert surface.finger_names(hand, "right") == spec.finger_joint_names_right
    assert surface.finger_names(hand, "left") == spec.left()


def test_scene_ranges(monkeypatch: pytest.MonkeyPatch) -> None:
    """Use distinct limits for each column and reject an absent dependent joint."""
    spec = HAND_REGISTRY[F1]
    right = spec.finger_joint_order_right
    names = right + spec.left(right)
    # Isolate scene extraction from the subprocess that loads vendor assets.
    monkeypatch.setattr(wrist_shift, "finger_ranges", lambda hand, vendor, emb: vendor)

    def scene(joints: tuple[str, ...]) -> mj.MjModel:
        """Build a scene with one hinge per body, in radians."""
        bodies = "".join(
            f'<body><joint name="{name}" range="0 {i}"/><geom size=".01"/></body>' for i, name in enumerate(joints, 1)
        )
        return mj.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/><worldbody>{bodies}</worldbody></mujoco>')

    ranges = wrist_shift.scene_finger_ranges(F1, scene(names), "bimanual")
    assert ranges == {name: (0, i) for i, name in enumerate(names, 1)}
    with pytest.raises(ValueError, match="11/12"):
        wrist_shift.scene_finger_ranges(F1, scene(names[:-1]), "bimanual")


def test_mimic_needs_its_own_column(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Read the recorded distal angle only when the joint has a column."""
    from dexengine.robots import wrist_hull

    urdf = tmp_path / "finger.urdf"
    urdf.write_text(
        '<robot><link name="palm"><visual><geometry><mesh/></geometry></visual></link>'
        '<joint type="fixed"><parent link="base"/><child link="palm"/></joint>'
        '<joint name="motor" type="revolute"><parent link="palm"/><child link="first"/></joint>'
        '<joint name="distal" type="revolute"><parent link="first"/>'
        '<child link="tip"/><mimic joint="motor" multiplier="1.1545"/></joint></robot>'
    )
    with pytest.raises(InputMissingError, match="distal.*mimic"):
        surface.hand_tree(str(urdf), "base", ("motor",))

    points = np.vstack([np.eye(3), np.zeros(3)])
    monkeypatch.setattr(wrist_hull, "visual_mesh", lambda path, link: (points, None, []))
    monkeypatch.setattr(wrist_hull, "reduce_hull", lambda vertices, cap: (vertices, {}))
    tree = surface.hand_tree(str(urdf), "base", ("motor", "distal"))
    frames = surface.finger_frames(tree, [[0, 0], [0, np.pi / 2]])
    np.testing.assert_array_equal(frames[0, :2], frames[1, :2])
    np.testing.assert_allclose(frames[1, 2, :3, 1], [0, 0, 1], atol=1e-12)


@pytest.mark.parametrize("side", ["right", "left"])
def test_f1_frames_match_mujoco(side: str) -> None:
    """Compare every moving group with the real rig, when local assets exist."""
    urdf = ROBOTS / "full_robot_gen/rby1_inspire_f1/rby1_inspire_f1.urdf"
    rig = ROBOTS / f"hands/inspire_f1/mjcf/{side}.xml"
    for path in (urdf, rig):
        if not path.is_file():
            pytest.skip(f"Missing generated asset: {path}")

    model = mj.MjModel.from_xml_path(str(rig))
    data = mj.MjData(model)
    names = surface.finger_names(F1, side)
    assert names == tuple(model.joint(i).name for i in range(6, 18))
    tree = surface.hand_tree(str(urdf), f"link_{side}_arm_6", names)
    assert len(tree["groups"]) == 13
    mount = ET.parse(urdf).find(f"joint[@name='{side}_mount_joint']")
    # Distinct angles expose swapped columns. Forward kinematics reads qpos directly.
    data.qpos[6:] = np.linspace(0.05, 0.6, 12)
    mj.mj_kinematics(model, data)
    base = data.body(f"{side}_base_link")
    frames = np.linalg.inv(surface._origin(mount)) @ surface.finger_frames(tree, data.qpos[None, 6:])[0]
    for group, frame in zip(tree["groups"][1:], frames[1:], strict=True):
        body = data.body(group["root"])
        rotation = base.xmat.reshape(3, 3).T
        # The rig XML rounds the original URDF transforms.
        np.testing.assert_allclose(frame[:3, 3], rotation @ (body.xpos - base.xpos), atol=1e-6)
        np.testing.assert_allclose(frame[:3, :3], rotation @ body.xmat.reshape(3, 3), atol=1e-5)
