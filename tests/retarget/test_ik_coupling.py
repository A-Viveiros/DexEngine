"""IK limit projection with coupled joints (Anvil: `LimitSets.couple` in dexengine/retarget/ik/model.py, also called by
`post.smooth`).

The IK clips every joint to its range on its own, so a motor clipped at its limit would leave its coupled joint off the
ratio. `LimitSets` reads the rig's joint equalities and puts every coupled joint back on ratio × motor after each clip.

Two groups, all fast (no GPU, no Isaac Sim, no data):
* toy fingers written here (2–3 hinges): always run;
* the real rigs (Inspire F1, the upstream hands): skipped, naming the missing file, when the git-ignored rigs are not
  built on this machine.
"""

from __future__ import annotations

from typing import Final

import mujoco
import numpy as np
import pytest

from dexengine.core import paths as P
from dexengine.core.hands import HAND_REGISTRY
from dexengine.core.layout import registry as R
from dexengine.retarget.ik.__main__ import H_STEP
from dexengine.retarget.ik.model import LimitSets, _configure_ik_spec, tracked_entities
from dexengine.retarget.ik.post import smooth

RATIO: Final[float] = 1.1545  # the F1's finger ratio; any non-zero value would do
MOTOR_HI: Final[float] = 1.5
FULL_TURN: Final[str] = "-3.14159265 3.14159265"  # wide enough to be a wrapping hinge (model.WRAP_WIDTH)
COUPLING: Final[str] = f'<joint name="distal_coupling" joint1="distal" joint2="motor" polycoef="0 {RATIO} 0 0 0"/>'
F1: Final[str] = "inspire_f1"
UPSTREAM_HANDS: Final[tuple[str, ...]] = tuple(
    sorted(h for h in R.RETARGET_HAND_ASSETS if not HAND_REGISTRY[h].coupled_joint_names_right)
)


def _toy(
    equalities: str = COUPLING,
    motor: str = f'range="0 {MOTOR_HI}"',
    distal: str = 'range="0 3.14"',
    tip: str = 'range="0 3.14"',
) -> mujoco.MjModel:
    """A toy finger: hinges motor → distal → tip in a chain, with the given joint attributes and equalities.

    Args:
        equalities: The body of the `<equality>` element.
        motor: Extra attributes of the `motor` hinge (range, ref, limited).
        distal: Extra attributes of the `distal` hinge.
        tip: Extra attributes of the `tip` hinge.

    Returns:
        The compiled model.
    """
    xml = f"""
    <mujoco>
      <compiler angle="radian"/>
      <worldbody>
        <body name="proximal">
          <joint name="motor" axis="0 0 1" {motor}/>
          <geom type="capsule" size="0.01" fromto="0 0 0 0.05 0 0"/>
          <body name="middle" pos="0.05 0 0">
            <joint name="distal" axis="0 0 1" {distal}/>
            <geom type="capsule" size="0.01" fromto="0 0 0 0.04 0 0"/>
            <body name="end" pos="0.04 0 0">
              <joint name="tip" axis="0 0 1" {tip}/>
              <geom type="capsule" size="0.01" fromto="0 0 0 0.03 0 0"/>
            </body>
          </body>
        </body>
      </worldbody>
      <equality>{equalities}</equality>
    </mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def _adr(model: mujoco.MjModel, joint: str) -> int:
    """qpos address of a named joint."""
    return int(model.joint(joint).qposadr[0])


def _plain_project(limits: LimitSets, q: np.ndarray) -> None:
    """The projection as it was before the coupling (wrap, then clip), written out to compare against.

    Args:
        limits: The model's limit sets.
        q: qpos, changed in place.
    """
    if limits.wrap_adr.size:
        q[limits.wrap_adr] = limits.wrap_lo + np.mod(q[limits.wrap_adr] - limits.wrap_lo, limits.wrap_w)
    if limits.clip_adr.size:
        q[limits.clip_adr] = np.clip(q[limits.clip_adr], limits.clip_lo, limits.clip_hi)


def _random_qpos(limits: LimitSets, nq: int, rng: np.random.Generator, n: int) -> np.ndarray:
    """``n`` random qpos rows reaching 0.5 rad past every clipped range and several turns past every wrapping one."""
    lo, hi = np.full(nq, -3.0), np.full(nq, 3.0)
    lo[limits.clip_adr], hi[limits.clip_adr] = limits.clip_lo - 0.5, limits.clip_hi + 0.5
    lo[limits.wrap_adr], hi[limits.wrap_adr] = -20.0, 20.0
    return rng.uniform(lo, hi, size=(n, nq))


def _ik_model(hand: str, side: str) -> mujoco.MjModel:
    """The IK model of a hand's installed rig, as stage 1 compiles it (one side, no object).

    Args:
        hand: HandSpec name.
        side: ``right`` or ``left``.

    Returns:
        The compiled IK model.
    """
    rig = P.hand_rig_dir(hand) / f"{side}.xml"
    if not rig.exists():
        pytest.skip(f"{hand}: rig {rig} is not built — run python -m dexengine.robots.vendor build / hand_rig.py")
    spec = mujoco.MjSpec.from_file(str(rig))
    return _configure_ik_spec(spec, tracked_entities(spec.compile(), (side,), 0), H_STEP)


# --- toy fingers ------------------------------------------------------------------------------------------------------
def test_project_puts_the_coupled_joint_back_on_the_ratio() -> None:
    """A motor pushed past its upper limit is clipped, and its coupled joint follows it to ratio × the limit."""
    model = _toy()
    limits = LimitSets.from_model(model)
    m, d = _adr(model, "motor"), _adr(model, "distal")
    q = np.zeros(model.nq)
    q[m], q[d] = 1.7, RATIO * 1.7
    limits.project(q)
    assert q[m] == MOTOR_HI
    assert q[d] == pytest.approx(RATIO * MOTOR_HI, abs=1e-12)


def test_project_below_the_lower_limit_clips_both() -> None:
    """Below the lower limit (0) motor and coupled joint end at 0 together."""
    model = _toy()
    limits = LimitSets.from_model(model)
    q = np.zeros(model.nq)
    q[_adr(model, "motor")], q[_adr(model, "distal")] = -0.2, -0.3
    limits.project(q)
    assert q[_adr(model, "motor")] == 0.0
    assert q[_adr(model, "distal")] == 0.0


def test_smooth_keeps_the_ratio_on_every_row() -> None:
    """The smoothing clips on its own; every output row still has coupled joint = ratio × motor."""
    model = _toy()
    limits = LimitSets.from_model(model)
    m, d = _adr(model, "motor"), _adr(model, "distal")
    raw = np.zeros((12, model.nq))
    raw[:, m] = np.linspace(1.2, 1.8, 12)  # crosses the motor's upper limit
    raw[:, d] = RATIO * raw[:, m]
    out = smooth(model, raw, limits, dt=0.02)
    assert out.qpos[:, m].max() == MOTOR_HI
    np.testing.assert_allclose(out.qpos[:, d], RATIO * out.qpos[:, m], rtol=0.0, atol=1e-12)


def test_without_couplings_project_is_the_plain_wrap_and_clip() -> None:
    """No joint equality: nothing is read, and the projection is byte for byte the plain wrap and clip."""
    model = _toy(equalities="", motor=f'range="{FULL_TURN}"')
    limits = LimitSets.from_model(model)
    assert limits.cpl_f.size == 0
    assert limits.wrap_adr.size == 1
    for q in _random_qpos(limits, model.nq, np.random.default_rng(0), 500):
        got, want = q.copy(), q.copy()
        limits.project(got)
        _plain_project(limits, want)
        assert got.tobytes() == want.tobytes()


def test_coupling_uses_mujocos_reference_offsets() -> None:
    """MuJoCo's joint equality counts from qpos0 (the joints' `ref`): y - y0 = c0 + c1 (x - x0). After `couple`, the
    equality's residual as MuJoCo computes it is 0."""
    model = _toy(
        equalities='<joint joint1="distal" joint2="motor" polycoef="0.1 1.1545 0 0 0"/>',
        motor=f'range="0 {MOTOR_HI}" ref="0.3"',
        distal='range="-0.5 3.14" ref="0.2"',
    )
    limits = LimitSets.from_model(model)
    data = mujoco.MjData(model)
    data.qpos[_adr(model, "motor")] = 0.8
    limits.couple(data.qpos)
    mujoco.mj_forward(model, data)
    eq_rows = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    assert eq_rows.sum() == 1
    assert abs(float(data.efc_pos[eq_rows][0])) < 1e-12
    assert data.qpos[_adr(model, "distal")] == pytest.approx(0.2 + 0.1 + 1.1545 * (0.8 - 0.3), abs=1e-12)


def test_inactive_equality_is_ignored() -> None:
    """A joint equality switched off in the model (`active="false"`) is not imposed."""
    model = _toy(equalities=f'<joint joint1="distal" joint2="motor" polycoef="0 {RATIO} 0 0 0" active="false"/>')
    assert LimitSets.from_model(model).cpl_f.size == 0


@pytest.mark.parametrize(
    ("toy_kwargs", "message"),
    [
        pytest.param(
            {"equalities": '<joint joint1="distal" joint2="motor" polycoef="0 1 0.1 0 0"/>'},
            "linear",
            id="non-linear polycoef",
        ),
        pytest.param({"equalities": '<joint joint1="distal" polycoef="0.2 0 0 0 0"/>'}, "two joints", id="one joint"),
        pytest.param({"distal": 'range="0 1.0"'}, "outside its range", id="follower range too small"),
        pytest.param({"motor": 'limited="false"'}, "unlimited driver", id="unlimited driver"),
        pytest.param({"motor": f'range="{FULL_TURN}"'}, "wrapping", id="wrapping driver"),
        pytest.param(
            {"equalities": COUPLING + '<joint joint1="tip" joint2="distal" polycoef="0 0.5 0 0 0"/>'},
            "drives another",
            id="chain",
        ),
        pytest.param(
            {"equalities": COUPLING + '<joint joint1="distal" joint2="tip" polycoef="0 1 0 0 0"/>'},
            "two drivers",
            id="two drivers",
        ),
    ],
)
def test_unsupported_couplings_are_refused(toy_kwargs: dict[str, str], message: str) -> None:
    """What `couple` cannot re-impose exactly stops the IK with an error instead of being guessed.

    Args:
        toy_kwargs: Arguments of `_toy` that make the unsupported case.
        message: Part of the expected error message.
    """
    with pytest.raises(ValueError, match=message):
        LimitSets.from_model(_toy(**toy_kwargs))


# --- real rigs --------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("side", ["right", "left"])
def test_f1_ik_model_reads_the_couplings_of_the_spec(side: str) -> None:
    """The F1's IK model gives the 6 couplings HandSpec declares: coupled joint, its motor, the ratio, no offset.

    Args:
        side: ``right`` or ``left``.
    """
    model = _ik_model(F1, side)
    limits = LimitSets.from_model(model)
    spec = HAND_REGISTRY[F1]
    want = {
        _adr(model, dep.replace("right_", f"{side}_", 1)): (
            _adr(model, spec.finger_joint_names_right[src].replace("right_", f"{side}_", 1)),
            ratio,
        )
        for dep, ratio, src in zip(
            spec.coupled_joint_names_right, spec.coupling_ratios, spec.coupling_source_idx, strict=True
        )
    }
    got = {int(f): (int(d), float(b)) for f, d, b in zip(limits.cpl_f, limits.cpl_d, limits.cpl_b, strict=True)}
    assert got == want
    assert not limits.cpl_a.any()


@pytest.mark.parametrize("hand", UPSTREAM_HANDS)
def test_upstream_hands_project_is_unchanged(hand: str) -> None:
    """The upstream hands have no joint equality: no coupling is read and the projection is byte for byte the plain
    wrap and clip, as before the Anvil change.

    Args:
        hand: A registered hand without coupled joints.
    """
    model = _ik_model(hand, "right")
    limits = LimitSets.from_model(model)
    assert limits.cpl_f.size == 0
    for q in _random_qpos(limits, model.nq, np.random.default_rng(0), 500):
        got, want = q.copy(), q.copy()
        limits.project(got)
        _plain_project(limits, want)
        assert got.tobytes() == want.tobytes()
