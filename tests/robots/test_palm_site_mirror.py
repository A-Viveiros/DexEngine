"""The left/right mirror check of the palm site offset (``robots/rig/sites.py``, ``_palm_site_offset``).

The left palm site is the right one with Y flipped, allowed only when the left palm frame is the mirror of the right
one. The check compares the palm and the finger attachments (where each finger leaves the palm), not the fingertips: a
finger drawn differently past its attachment (the Inspire F1 left thumb) does not move the palm frame.

Fast: toy URDFs need nothing. The F1 test reads the staged company URDFs (git-ignored) and is skipped when they are
missing.
"""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from typing import Final

import numpy as np
import pytest

from dexengine.robots.rig import sites as S
from dexengine.robots.rig.urdf_kin import Urdf

OFFSET: Final[tuple[float, float, float]] = (-0.0049, 0.0103, 0.0430)
MIRROR: Final[np.ndarray] = np.array([1.0, -1.0, 1.0])

LIMIT: Final[str] = '<axis xyz="1 0 0"/><limit lower="0" upper="1.5" effort="1" velocity="1"/>'

# A palm (root) with a fixed plate, and two two-segment fingers: one hangs from the plate, one from the root.
TOY_URDF: Final[str] = """<robot name="toy">
  <link name="{s}_palm"/><link name="{s}_plate"/>
  <link name="{s}_a1"/><link name="{s}_a2"/><link name="{s}_b1"/><link name="{s}_b2"/>
  <joint name="{s}_plate_joint" type="fixed"><parent link="{s}_palm"/><child link="{s}_plate"/>
    <origin xyz="0 0 0.03" rpy="0 0 0"/></joint>
  <joint name="{s}_a1_joint" type="revolute"><parent link="{s}_plate"/><child link="{s}_a1"/>
    <origin xyz="0.01 {ya} 0.10" rpy="0 0 0"/>{lim}</joint>
  <joint name="{s}_a2_joint" type="revolute"><parent link="{s}_a1"/><child link="{s}_a2"/>
    <origin xyz="0 {ya2} 0.04" rpy="0 0 0"/>{lim}</joint>
  <joint name="{s}_b1_joint" type="revolute"><parent link="{s}_palm"/><child link="{s}_b1"/>
    <origin xyz="0 {yb} 0.11" rpy="0 0 0"/>{lim}</joint>
  <joint name="{s}_b2_joint" type="revolute"><parent link="{s}_b1"/><child link="{s}_b2"/>
    <origin xyz="0 0 0.04" rpy="0 0 0"/>{lim}</joint>
</robot>
"""


def _spec() -> SimpleNamespace:
    """The HandSpec fields the check reads, for the toy hand."""
    return SimpleNamespace(
        palm_site_offset=OFFSET, palm_fk_body_right="right_palm", tip_body_names_right=("right_a2", "right_b2")
    )


def _vname(name: str, side: str) -> str:
    """HandSpec (right_) spelling → ``side`` spelling, as vendor_link_name does with the default ``{side}_`` prefix."""
    return f"{side}_" + name.removeprefix("right_")


def _toy_pair(tmp_path: Path, *, left_a2_dy: float = 0.0, left_a1_dy: float = 0.0):
    """(urdf_of_side) for a right toy hand and its Y-mirrored left; the left can be bent past (``left_a2_dy``) or at
    (``left_a1_dy``) a finger attachment."""
    files = {}
    for side, sign in (("right", 1.0), ("left", -1.0)):
        dy2, dy1 = (left_a2_dy, left_a1_dy) if side == "left" else (0.0, 0.0)
        xml = TOY_URDF.format(s=side, ya=sign * 0.02 + dy1, ya2=dy2, yb=sign * -0.02, lim=LIMIT)
        files[side] = tmp_path / f"{side}.urdf"
        files[side].write_text(xml)
    return lambda side: Urdf(files[side])


def test_attachments_are_where_fingers_leave_the_palm(tmp_path: Path) -> None:
    urdf = _toy_pair(tmp_path)("right")
    assert S._finger_attachments(urdf, "right_palm") == ["right_a1", "right_b1"]


def test_mirror_hand_flips_y(tmp_path: Path) -> None:
    off = S._palm_site_offset(_spec(), "left", _toy_pair(tmp_path), _vname)
    np.testing.assert_array_equal(off, np.asarray(OFFSET) * MIRROR)


def test_right_side_is_unchanged(tmp_path: Path) -> None:
    np.testing.assert_array_equal(S._palm_site_offset(_spec(), "right", _toy_pair(tmp_path), _vname), OFFSET)


def test_finger_drawn_differently_past_its_attachment_passes(tmp_path: Path) -> None:
    """Like the F1 left thumb: the second segment is 5 mm off the mirror, the palm frame is not."""
    off = S._palm_site_offset(_spec(), "left", _toy_pair(tmp_path, left_a2_dy=0.005), _vname)
    np.testing.assert_array_equal(off, np.asarray(OFFSET) * MIRROR)


def test_attachment_off_the_mirror_is_refused(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="Mismatch at 'right_a1' 2.000 mm"):
        S._palm_site_offset(_spec(), "left", _toy_pair(tmp_path, left_a1_dy=0.002), _vname)


def test_inspire_f1_palm_frame_is_a_mirror_though_its_thumb_tip_is_not() -> None:
    """The company F1 URDFs: the old fingertip rule fails at the thumb, the palm-frame rule passes."""
    hands = S.load_specs()
    spec = hands.HAND_REGISTRY["inspire_f1"]
    vend = S.vendor_of("inspire_f1", hands)
    paths = {side: S.vendor_paths(vend, side)[0] for side in ("right", "left")}
    missing = [str(p) for p in paths.values() if not p.exists()]
    if missing:
        pytest.skip(f"inspire_f1: staged URDF missing {missing} — run scripts/anvil/stage_inspire_f1.sh")
    urdf = {side: Urdf(p) for side, p in paths.items()}

    def vname(name: str, side: str) -> str:
        return S.vendor_link_name(spec, name, side)

    tip = spec.tip_body_names_right[0]  # the thumb
    gap = np.max(np.abs(urdf["left"].fk_world(vname(tip, "left"))[:3, 3] - MIRROR * urdf["right"].fk_world(tip)[:3, 3]))
    assert gap > S._MIRROR_TOL_M, "the F1 thumb tip is expected off the mirror (finding N5)"
    test_spec = SimpleNamespace(
        palm_site_offset=OFFSET,
        palm_fk_body_right=spec.palm_fk_body_right,
        tip_body_names_right=spec.tip_body_names_right,
    )
    off = S._palm_site_offset(test_spec, "left", lambda side: urdf[side], vname)
    np.testing.assert_array_equal(off, np.asarray(OFFSET) * MIRROR)
