"""Anvil: initial-pose repair optimises motors and checks all finger joints."""

from dataclasses import replace
from types import ModuleType

import numpy as np
import pytest

from dexengine.core.hands import HAND_REGISTRY


@pytest.fixture
def cfg(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    """Set the active hand and arm before f0 constructs its global HandCfg."""
    monkeypatch.setenv("DEXENGINE_ARM", "rby1")
    monkeypatch.setenv("DEXENGINE_HAND", "inspire_f1")
    from dexengine.retarget.f0 import repair_cfg

    return repair_cfg


def test_f1_expands_motors_in_qpos_order(cfg: ModuleType) -> None:
    """The two thumb followers share one motor. Each other finger has one follower."""
    hand = cfg.HandCfg("inspire_f1", "rby1")
    assert (hand.H, hand.n_f, hand.n_indep, hand.nd) == (18, 12, 6, 12)
    assert hand.indep_idx == [0, 1, 4, 6, 8, 10]
    motors = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    full = hand.expand(motors)
    np.testing.assert_array_equal(full[hand.indep_idx], motors)
    np.testing.assert_allclose(full[[2, 3]], [0.2 * 1.2953, 0.2 * 1.1608479])
    np.testing.assert_allclose(full[[5, 7, 9, 11]], motors[2:] * 1.1545)


def test_expansion_follows_spec(cfg: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """Changing the column order and ratio in the spec needs no per-hand f0 entry."""
    base = HAND_REGISTRY["inspire_f1"]
    spec = replace(
        base,
        name="test_hand",
        finger_joint_order_right=base.finger_joint_names_right + base.coupled_joint_names_right,
        coupling_ratios=(0.5, *base.coupling_ratios[1:]),
    )
    monkeypatch.setitem(cfg._HS_CACHE, spec.name, spec)
    hand = cfg.HandCfg(spec.name, "rby1")
    assert hand.indep_idx == list(range(6))
    assert hand.expand([0, 0.2, 0, 0, 0, 0])[6] == pytest.approx(0.1)


@pytest.mark.parametrize("size", [1, 5, 12])
def test_f1_rejects_wrong_motor_count(cfg: ModuleType, size: int) -> None:
    """A single value must not silently broadcast to every motor."""
    hand = cfg.HandCfg("inspire_f1", "rby1")
    with pytest.raises(ValueError, match="6 motors"):
        hand.expand(np.zeros(size))


@pytest.mark.parametrize("name", ["dg5f_s", "sharpa_wave", "wuji2", "xhand_pro"])
def test_fully_actuated_expansion_is_identity(cfg: ModuleType, name: str) -> None:
    """The four original hands keep their motor order and float64 array."""
    hand = cfg.HandCfg(name, "rby1")
    assert hand.order == list(HAND_REGISTRY[name].finger_joint_names_right)
    assert hand.indep_idx == list(range(hand.n_f))
    motors = np.arange(hand.n_f, dtype=float)
    assert hand.expand(motors) is motors
