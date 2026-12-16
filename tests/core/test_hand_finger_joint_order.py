"""HandSpec.finger_joint_order_right: the full finger qpos order a coupled hand (Inspire F1) must state.

Fast tests: no GPU, no Isaac Sim, no vendor files.
"""

from __future__ import annotations

import dataclasses
from typing import Final

import pytest

from dexengine.core.hands import HAND_REGISTRY
from dexengine.core.hands.spec import HandSpec

#: The four hands upstream ships (none has coupled joints).
UPSTREAM_HANDS: Final[tuple[str, ...]] = ("dg5f_s", "sharpa_wave", "wuji2", "xhand_pro")

#: Inspire F1 right hand, as in its vendor URDF: 6 motors, 6 coupled joints (mimic ratios of the URDF).
F1_MOTORS: Final[tuple[str, ...]] = tuple(
    f"right_{j}_joint" for j in ("thumb_1", "thumb_2", "index_1", "middle_1", "ring_1", "little_1")
)
F1_COUPLED: Final[tuple[str, ...]] = tuple(
    f"right_{j}_joint" for j in ("thumb_3", "thumb_4", "index_2", "middle_2", "ring_2", "little_2")
)
F1_ORDER: Final[tuple[str, ...]] = tuple(
    f"right_{j}_joint"
    for j in (
        "thumb_1", "thumb_2", "thumb_3", "thumb_4", "index_1", "index_2",
        "middle_1", "middle_2", "ring_1", "ring_2", "little_1", "little_2",
    )
)  # fmt: skip


def f1_like_spec(**changes: object) -> HandSpec:
    """A valid F1-shaped HandSpec, with ``changes`` applied (``__post_init__`` runs on the result).

    Args:
        **changes: HandSpec fields to override.

    Returns:
        The spec; building it raises ValueError when the fields are inconsistent.
    """
    spec = HandSpec(
        name="f1_like",
        finger_joint_names_right=F1_MOTORS,
        finger_joint_group_idx=(0, 0, 1, 2, 3, 4),
        coupled_joint_names_right=F1_COUPLED,
        coupling_ratios=(1.2953, 1.1608479, 1.1545, 1.1545, 1.1545, 1.1545),
        coupling_source_idx=(1, 1, 2, 3, 4, 5),
        hand_qpos_dim=18,
        tip_body_names_right=tuple(f"right_{f}_tip" for f in ("thumb", "index", "middle", "ring", "little")),
        palm_fk_body_right="right_base_link",
        contact_body_regex_right="right_.*",
        urdf_subtree_root="{side}_base_link",
        mount_face_to_root=0.0,
        finger_joint_order_right=F1_ORDER,
        finger_kp=5.0,
        finger_kd=1.25,
        finger_effort=1.0,
        finger_velocity=2.0,
    )
    return dataclasses.replace(spec, **changes)


@pytest.mark.parametrize("hand", UPSTREAM_HANDS)
def test_upstream_hands_state_an_empty_order(hand: str) -> None:
    """The four upstream hands load from their YAML and keep the default (no coupled joints)."""
    spec = HAND_REGISTRY[hand]
    assert spec.finger_joint_order_right == ()
    assert spec.hand_qpos_dim == 6 + spec.n_fingers


def test_inspire_f1_yaml_loads() -> None:
    """configs/robots/hands/inspire_f1.yaml: 6 motors, 6 coupled joints, 12 joints in URDF order, 18 qpos columns."""
    spec = HAND_REGISTRY["inspire_f1"]
    assert spec.finger_joint_names_right == F1_MOTORS
    assert spec.coupled_joint_names_right == F1_COUPLED
    assert spec.finger_joint_order_right == F1_ORDER
    assert spec.hand_qpos_dim == 18


def test_f1_like_spec_is_accepted() -> None:
    """12 joints in URDF order, the 6 motors in action order, 6 + 12 qpos columns."""
    spec = f1_like_spec()
    assert spec.finger_joint_order_right.index("right_index_2_joint") == 11 - 6  # qpos column 11


def test_coupled_hand_without_order_is_refused() -> None:
    """A coupled hand must say how its qpos interleaves motors and coupled joints."""
    with pytest.raises(ValueError, match="no finger_joint_order_right"):
        f1_like_spec(finger_joint_order_right=())


def test_order_missing_a_joint_is_refused() -> None:
    """Every independent and coupled joint appears once."""
    with pytest.raises(ValueError, match="missing"):
        f1_like_spec(finger_joint_order_right=F1_ORDER[:-1], hand_qpos_dim=17)


def test_order_repeating_a_joint_is_refused() -> None:
    """A repeated joint would shift every later column."""
    with pytest.raises(ValueError, match="repeats"):
        f1_like_spec(finger_joint_order_right=(*F1_ORDER[:-1], F1_ORDER[0]))


def test_motors_out_of_action_order_are_refused() -> None:
    """Swapping index_1 and middle_1 in the qpos order would send index commands to the middle finger."""
    swapped = list(F1_ORDER)
    i, m = swapped.index("right_index_1_joint"), swapped.index("right_middle_1_joint")
    swapped[i], swapped[m] = swapped[m], swapped[i]
    with pytest.raises(ValueError, match="other joints"):
        f1_like_spec(finger_joint_order_right=tuple(swapped))


def test_qpos_width_must_match_the_order() -> None:
    """hand_qpos_dim = 6 virtual wrist + every finger joint."""
    with pytest.raises(ValueError, match="hand_qpos_dim 12"):
        f1_like_spec(hand_qpos_dim=12)


def test_coupling_tables_must_have_one_entry_per_coupled_joint() -> None:
    """Names, ratios and sources are read side by side."""
    with pytest.raises(ValueError, match="one entry per coupled joint"):
        f1_like_spec(coupling_ratios=(1.2953,))


def test_coupling_source_must_index_a_motor() -> None:
    """A source index past the motor list would couple a joint to nothing."""
    with pytest.raises(ValueError, match="out of range"):
        f1_like_spec(coupling_source_idx=(1, 1, 2, 3, 4, 6))
