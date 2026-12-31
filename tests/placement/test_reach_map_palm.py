"""Anvil: check the RB-Y1 wrist and palm selection for each hand."""

from argparse import Namespace

import pytest

from dexengine.core.hands import HAND_REGISTRY
from dexengine.placement.reach_map.build import _link_groups


@pytest.mark.parametrize("side", ["right", "left"])
@pytest.mark.parametrize(
    ("hand", "include_palm"),
    [("inspire_f1", True), ("xhand_pro", True), ("sharpa_wave", True), ("dg5f_s", False), ("wuji2", False)],
)
def test_palm_selection(hand: str, include_palm: bool, side: str) -> None:
    """Include the configured F1 palm and preserve the original hands' selection."""
    ee = HAND_REGISTRY[hand].urdf_palm_frame_right.replace("right_", f"{side}_", 1)
    names = [f"link_{side}_arm_{i}" for i in range(7)]
    if hand == "sharpa_wave":
        names.extend([f"{side}_hand_flange", f"{side}_hand_wrist"])
    names.extend([ee, "unrelated_base_link"])
    _, selected = _link_groups(Namespace(arm="rby1", hand=hand, side=side), names, ee)
    expected = [5, 6]
    if include_palm:
        expected.extend(range(7, len(names) - 1))
    assert selected == expected
