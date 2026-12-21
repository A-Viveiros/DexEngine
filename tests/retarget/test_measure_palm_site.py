"""Palm site measurement (scripts/anvil/measure_palm_site.py) on a toy hand with a known misplaced site.

Fast (no GPU, no data, no rig): a body with the rig's six base joints and a ``right_palm`` site, posed at random; the
targets sit at a known offset from the site in the body frame, so the measured arrows must return that offset.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType
from typing import Final

import mujoco
import numpy as np
import pytest

SCRIPT: Final[Path] = Path(__file__).resolve().parents[2] / "scripts" / "anvil" / "measure_palm_site.py"
HAND: Final[str] = "inspire_f1"  # palm_fk_body_right = right_base_link
TRUE_SHIFT: Final[np.ndarray] = np.array([-0.005, 0.010, 0.043])
SITE_NOW: Final[tuple[float, float, float]] = (0.001, -0.002, 0.003)
ROWS: Final[int] = 50

TOY: Final[str] = """
<mujoco>
  <worldbody>
    <body name="right_base_link">
      <joint name="tx" type="slide" axis="1 0 0"/><joint name="ty" type="slide" axis="0 1 0"/>
      <joint name="tz" type="slide" axis="0 0 1"/><joint name="rx" axis="1 0 0"/>
      <joint name="ry" axis="0 1 0"/><joint name="rz" axis="0 0 1"/>
      <geom type="box" size="0.02 0.03 0.04"/>
      {palm_site}
      <body name="child" pos="0 0 0.1"><geom type="sphere" size="0.01"/>{child_site}</body>
    </body>
  </worldbody>
</mujoco>
"""


def _script() -> ModuleType:
    """Import the script as a module (scripts/ is not a package)."""
    spec = importlib.util.spec_from_file_location("measure_palm_site", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # @dataclass looks the module up here
    spec.loader.exec_module(mod)
    return mod


def _toy(site_on_child: bool = False) -> mujoco.MjModel:
    """The toy hand; with ``site_on_child`` the palm site sits on a child body instead of the palm body."""
    site = f'<site name="right_palm" pos="{" ".join(map(str, SITE_NOW))}"/>'
    xml = TOY.format(palm_site="" if site_on_child else site, child_site=site if site_on_child else "")
    return mujoco.MjModel.from_xml_string(xml)


def _posed_targets(model: mujoco.MjModel, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """Random poses and, per pose, a target at TRUE_SHIFT from the site in the body frame."""
    qpos = np.column_stack([rng.uniform(-0.3, 0.3, (ROWS, 3)), rng.uniform(-np.pi, np.pi, (ROWS, 3))])
    data = mujoco.MjData(model)
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_base_link")
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "right_palm")
    targets = np.empty((ROWS, 3))
    for j, row in enumerate(qpos):
        data.qpos[:] = row
        mujoco.mj_kinematics(model, data)
        targets[j] = data.site_xpos[site] + data.xmat[body].reshape(3, 3) @ TRUE_SHIFT
    return qpos, targets


def test_arrows_return_the_known_shift() -> None:
    mod = _script()
    model = _toy()
    qpos, targets = _posed_targets(model, np.random.default_rng(0))
    site, body = mod.palm_site_ids(model, HAND, "right")
    arrows = mod.site_arrows(model, qpos, targets, site, body)
    np.testing.assert_allclose(arrows, np.broadcast_to(TRUE_SHIFT, arrows.shape), atol=1e-12)
    summary = mod.summarize(arrows)
    np.testing.assert_allclose(summary.median_mm, 1e3 * TRUE_SHIFT, atol=1e-6)
    assert summary.spread_p90_mm == pytest.approx(0.0, abs=1e-6)


def test_world_frame_error_is_not_constant_but_hand_frame_arrow_is() -> None:
    """Why the hand frame: the same misplaced site gives arrows that turn with the hand in the world frame."""
    mod = _script()
    model = _toy()
    qpos, targets = _posed_targets(model, np.random.default_rng(1))
    site, body = mod.palm_site_ids(model, HAND, "right")
    arrows = mod.site_arrows(model, qpos, targets, site, body)
    data = mujoco.MjData(model)
    world = []
    for j, row in enumerate(qpos):
        data.qpos[:] = row
        mujoco.mj_kinematics(model, data)
        world.append(targets[j] - data.site_xpos[site])
    assert np.ptp(np.asarray(world), axis=0).max() > 0.02
    assert np.ptp(arrows, axis=0).max() < 1e-12


def test_site_on_another_body_is_refused() -> None:
    mod = _script()
    with pytest.raises(ValueError, match="not on the palm_fk_body"):
        mod.palm_site_ids(_toy(site_on_child=True), HAND, "right")


def test_left_is_read_in_right_coordinates() -> None:
    """The mirror applied to left arrows is the rig builder's: Y flips, X and Z stay."""
    mod = _script()
    np.testing.assert_array_equal(np.array([1.0, 2.0, 3.0]) * mod.MIRROR, [1.0, -2.0, 3.0])
