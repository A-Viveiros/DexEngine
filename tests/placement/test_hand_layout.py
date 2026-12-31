"""Anvil: check finger block addresses independently of robot assets."""

import json
from pathlib import Path

import numpy as np
import pytest

from dexengine.core import paths, qpos_layout
from dexengine.core.hands import HAND_REGISTRY
from dexengine.placement.collision.hand_layout import HandLayout


@pytest.mark.parametrize("hand", ["inspire_f1", "dg5f_s", "sharpa_wave", "wuji2", "xhand_pro"])
def test_finger_blocks(hand: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep both wrists out of the finger blocks and include each dependent column."""
    spec = HAND_REGISTRY[hand]
    right = spec.finger_joint_order_right if hand == "inspire_f1" else spec.finger_joint_names_right
    width = spec.hand_qpos_dim
    info = {"combo": paths.combo_id("rby1", hand), "robot_type": hand}
    (tmp_path / "task_info.json").write_text(json.dumps(info))
    addresses = qpos_layout.Layout(str(tmp_path), 2 * width, width, hands={"right": 0, "left": width})
    monkeypatch.setattr(qpos_layout, "read", lambda _: addresses)
    monkeypatch.setattr(HandLayout, "_aa_joints", lambda _: {})

    layout = HandLayout(tmp_path, urdf="unused.urdf", quiet=True)
    assert layout.finger_off == 6
    assert layout.nF == (12 if hand == "inspire_f1" else spec.n_fingers)
    assert layout.finger_names == {"right": right, "left": spec.left(right)}
    row = np.arange(2 * width)
    fingers, _ = layout.hand_blocks(row)
    np.testing.assert_array_equal(fingers["right"], row[6:width])
    np.testing.assert_array_equal(fingers["left"], row[width + 6 :])
