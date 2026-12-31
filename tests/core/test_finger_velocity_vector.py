"""Anvil: finger speed limits for the full trajectory and the independent motors."""

import numpy as np
import pytest

from dexengine.core.hands import HAND_REGISTRY
from dexengine.core.hands.helpers import finger_velocity_applied, finger_velocity_vector, per_joint
from dexengine.placement.collision import hand_surface
from dexengine.placement.retime import stretch


@pytest.mark.parametrize("hand", ["dg5f_s", "sharpa_wave", "wuji2", "xhand_pro"])
def test_original_velocity_vector(hand: str) -> None:
    """Preserve the exact motor limits and order of each original hand."""
    spec = HAND_REGISTRY[hand]
    assert finger_velocity_vector(spec) == per_joint(finger_velocity_applied(spec), spec.finger_joint_names_right)


def test_f1_velocity_vector() -> None:
    """Check all twelve columns, including both followers of the second thumb motor."""
    thumb = 0.4746
    finger = 1.5286
    expected = (2.0944, thumb, thumb * 1.2953, thumb * 1.1608479) + (finger, finger * 1.1545) * 4
    assert finger_velocity_vector(HAND_REGISTRY["inspire_f1"]) == pytest.approx(expected)


def test_f1_stretch_matches_independent_motors() -> None:
    """Move each motor separately and check the same slowdown with all followers present."""
    spec = HAND_REGISTRY["inspire_f1"]
    caps = np.array(per_joint(finger_velocity_applied(spec), spec.finger_joint_names_right))
    motors = np.vstack([np.zeros(6), np.eye(6)]).cumsum(axis=0) * caps * stretch.FRAME_DT * 2
    joints = motors[:, [0, 1, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5]]
    joints *= [1, 1, 1.2953, 1.1608479] + [1, 1.1545] * 4
    expected = stretch.finger_floor({"right": motors}, caps * stretch.FRAME_DT)
    actual = hand_surface.finger_floor_for(None, spec.name, stretch.SAFETY, fq={"right": joints})
    np.testing.assert_allclose(actual, expected)
