"""Criterion-1 checker (scripts/anvil/check_coupling.py) on a hand-made qpos with a known coupling error.

Fast (no GPU, no data). Uses the installed Inspire F1 rig as the qpos layout and is skipped, naming the missing file,
when the git-ignored rig is not built on this machine.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from types import ModuleType
from typing import Final

import mujoco
import numpy as np
import pytest

from dexengine.core import paths as P
from dexengine.core.hands import HAND_REGISTRY

CHECKER: Final[Path] = Path(__file__).resolve().parents[2] / "scripts" / "anvil" / "check_coupling.py"
F1: Final[str] = "inspire_f1"
BAD_ROW: Final[int] = 5
BAD_DEG: Final[float] = 1.0


def _checker() -> ModuleType:
    """Import the script as a module (scripts/ is not a package)."""
    spec = importlib.util.spec_from_file_location("check_coupling", CHECKER)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # @dataclass looks the module up here
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture
def f1_rig() -> Path:
    """The installed F1 right rig, used as the clip scene."""
    rig = P.hand_rig_dir(F1) / "right.xml"
    if not rig.exists():
        pytest.skip(f"{F1}: rig {rig} is not built — run hand_rig.py {F1}")
    return rig


def _coupled_qpos(rig: Path, rows: int) -> np.ndarray:
    """Random motor angles inside their ranges, coupled joints exactly on ratio × motor."""
    model = mujoco.MjModel.from_xml_path(str(rig))
    spec = HAND_REGISTRY[F1]
    rng = np.random.default_rng(0)
    q = np.zeros((rows, model.nq))
    for name in spec.finger_joint_names_right:
        j = model.joint(name)
        q[:, j.qposadr[0]] = rng.uniform(*model.jnt_range[j.id], size=rows)
    for dep, ratio, src in zip(
        spec.coupled_joint_names_right, spec.coupling_ratios, spec.coupling_source_idx, strict=True
    ):
        motor = model.joint(spec.finger_joint_names_right[src]).qposadr[0]
        q[:, model.joint(dep).qposadr[0]] = ratio * q[:, motor]
    return q


def test_checker_passes_on_the_ratio_and_finds_an_error(f1_rig: Path, tmp_path: Path) -> None:
    """On-ratio rows pass; a 1° error on one coupled joint in one row is reported with its joint and row."""
    check = _checker()
    model = mujoco.MjModel.from_xml_path(str(f1_rig))
    q = _coupled_qpos(f1_rig, 20)
    good = tmp_path / "good.npz"
    np.savez(good, qpos=q)
    assert max(e.max_deg for e in check.coupling_errors(good, F1, scene=f1_rig)) < 1e-9

    q[BAD_ROW, model.joint("right_index_2_joint").qposadr[0]] += math.radians(BAD_DEG)
    bad = tmp_path / "bad.npz"
    np.savez(bad, qpos=q)
    errors = check.coupling_errors(bad, F1, scene=f1_rig)
    worst = max(errors, key=lambda e: e.max_deg)
    assert (worst.joint, worst.row) == ("right_index_2_joint", BAD_ROW)
    assert worst.max_deg == pytest.approx(BAD_DEG, abs=1e-9)
    assert {e.side for e in errors} == {"right"}  # a one-hand scene checks only its side


def test_checker_refuses_a_hand_without_coupled_joints(f1_rig: Path, tmp_path: Path) -> None:
    """Criterion 1 does not apply to a fully actuated hand: asking for it is an error, not a silent pass."""
    npz = tmp_path / "q.npz"
    np.savez(npz, qpos=np.zeros((3, mujoco.MjModel.from_xml_path(str(f1_rig)).nq)))
    with pytest.raises(ValueError, match="no coupled joints"):
        _checker().coupling_errors(npz, "xhand_pro", scene=f1_rig)


def test_checker_refuses_a_qpos_that_does_not_match_the_scene(f1_rig: Path, tmp_path: Path) -> None:
    """A qpos width other than the scene's nq is refused instead of read with shifted columns."""
    npz = tmp_path / "q.npz"
    np.savez(npz, qpos=np.zeros((3, 7)))
    with pytest.raises(ValueError, match="does not match"):
        _checker().coupling_errors(npz, F1, scene=f1_rig)
