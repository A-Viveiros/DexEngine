"""Write a fixed-camera sidecar (`<out>.cam.json`) for `dexengine.record.viz.retarget_render` from a scene alone.

`dexengine.record.viz.mano_render` normally writes this sidecar, but it only reads TACO. This helper builds the same
record for any retarget folder or stage-2 tree: the view direction and field of view of the scene's own `front`
camera, aimed at the centre of the hands and objects over the whole clip, at a distance that keeps them in frame.

Run with the retarget venv:
    python custom_scripts/viz_camera.py --scene-dir <dir> --traj <file under 0/> --out <video>.cam.json
"""

import argparse
import json
import sys
from pathlib import Path
from typing import Final

import mujoco
import numpy as np

from dexengine.core.desk import DESK_TOP_SURFACE_Z
from dexengine.record.viz.mano_model import RZ_MINUS_90

FIT_MARGIN: Final[float] = 1.1
FIT_PERCENTILE: Final[float] = 95.0
FRAME_SAMPLES: Final[int] = 60
PARKED_BELOW_Z: Final[float] = -0.05


def _tracked_bodies(model: mujoco.MjModel) -> list[int]:
    """Ids of the hand and object bodies (the retarget scenes name them right_*, left_* and *_object)."""
    ids = []
    for i in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) or ""
        if name.startswith(("right_", "left_")) or name.endswith("_object"):
            ids.append(i)
    if not ids:
        raise SystemExit("[viz_camera] the scene has no right_*/left_*/*_object bodies to frame")
    return ids


def _body_points(model: mujoco.MjModel, qpos: np.ndarray, bodies: list[int]) -> np.ndarray:
    """Positions (scene frame) of the tracked bodies over a sample of frames."""
    data = mujoco.MjData(model)
    points = []
    for t in np.linspace(0, len(qpos) - 1, min(FRAME_SAMPLES, len(qpos))).astype(int):
        data.qpos[:] = qpos[t]
        mujoco.mj_kinematics(model, data)
        points.append(data.xpos[bodies].copy())
    return np.concatenate(points)


def camera_sidecar(scene_dir: Path, traj: str, width: int, height: int) -> dict:
    """The sidecar record (world frame, the keys `retarget_render` reads) for one scene and trajectory.

    Args:
        scene_dir: Folder holding `scene.xml` and `0/<traj>`.
        traj: Trajectory file name under `0/`.
        width: Video width in pixels.
        height: Video height in pixels.

    Returns:
        The camera record.
    """
    model = mujoco.MjModel.from_xml_path(str(scene_dir / "scene.xml"))
    npz = np.load(scene_dir / "0" / traj)
    qpos = npz["qpos"]
    if "frequency" in npz.files:
        fps = float(npz["frequency"])
    else:  # stage-1 trajectories keep their time step in task_info.json instead
        fps = 1.0 / float(json.loads((scene_dir / "task_info.json").read_text(encoding="utf-8"))["ref_dt"])
    if qpos.shape[1] != model.nq:
        raise SystemExit(f"[viz_camera] {traj}: qpos width {qpos.shape[1]} != scene nq {model.nq}")
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "front")
    if cam < 0:
        raise SystemExit(f"[viz_camera] {scene_dir / 'scene.xml'} has no 'front' camera")
    # A MuJoCo camera looks along its local -z axis.
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)
    view_dir = -data.cam_xmat[cam].reshape(3, 3)[:, 2]
    fov_deg = float(model.cam_fovy[cam])

    points = _body_points(model, qpos, _tracked_bodies(model))
    # Stage 2 parks an idle hand below the floor; it is hidden and would only widen the shot.
    points = points[points[:, 2] > PARKED_BELOW_Z]
    target = (points.min(axis=0) + points.max(axis=0)) / 2
    radius = float(np.percentile(np.linalg.norm(points - target, axis=1), FIT_PERCENTILE))
    dist = FIT_MARGIN * radius / np.tan(np.radians(fov_deg) / 2)

    # retarget_render maps world to scene as Rz(+90°)·(p − desk); this is its inverse.
    desk = np.array([0.0, 0.0, DESK_TOP_SURFACE_Z])
    return {
        "frame": "world",
        "dir": (RZ_MINUS_90 @ view_dir).tolist(),
        "dist": dist,
        "target": (RZ_MINUS_90 @ target + desk).tolist(),
        "target_mode": "fixed",
        "fov_deg": fov_deg,
        "up": [0.0, 0.0, 1.0],
        "width": width,
        "height": height,
        "n_frames": int(len(qpos)),
        "fps": fps,
        "tree_dir": str(scene_dir),
        "desk_height": DESK_TOP_SURFACE_Z,
        "source": "custom_scripts/viz_camera.py",
    }


def main() -> int:
    """Parse the options and write the sidecar."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scene-dir", type=Path, required=True)
    parser.add_argument("--traj", required=True, help="trajectory file under <scene-dir>/0/")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=720)
    args = parser.parse_args()
    record = camera_sidecar(args.scene_dir, args.traj, args.width, args.height)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(record, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
