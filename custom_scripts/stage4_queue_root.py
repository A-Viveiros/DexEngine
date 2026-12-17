"""Write the stage-4 queue root of one campaign manifest (read by dexengine.rl.checkpoints via DEXENGINE_RL_QUEUE_ROOT).

The queue root declares which tree generation each campaign checkpoint was trained on (dexengine.rl.slot_generation):
  clip_tree_sha/<hand>/<manifest sha12>.tsv  the training fingerprint (sha256 of task_info.json) of every primary clip
  TURNOVER.tsv                               generation changes since; written with its header only (no change yet)
The site tool that normally writes them is not shipped. This writes them from the trees as they are now, so run it
before the campaign trains: it refuses fingerprints that do not reproduce the manifest's per-axis fingerprints, and an
existing table is only re-checked, never rewritten.

  python custom_scripts/stage4_queue_root.py --manifest <dir>/<hand>/manifest.json --queue-root <dir> --data-root /data
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from dexengine.rl import slot_generation as SG  # noqa: E402


def axis_tree_roots(man: dict, data_root: Path) -> dict[str, Path]:
    """{axis: its tree folder} from the manifest's bundles; an axis whose bundles name two folders dies."""
    roots: dict[str, set[str]] = {}
    for b in man["bundles"]:
        roots.setdefault(b["axis"], set()).add(b["tree_root"])
    if bad := {a: sorted(r) for a, r in roots.items() if len(r) != 1}:
        raise SystemExit(f"[QUEUE_ROOT] axes with more than one tree root: {bad}")
    return {a: data_root / r.pop() for a, r in roots.items()}


def frozen_rows(man: dict, man_sha: str, data_root: Path) -> list[tuple[str, str, str, str]]:
    """The frozen table rows (SG.FROZEN_HEAD) measured from the trees; dies unless they reproduce the manifest."""
    roots = axis_tree_roots(man, data_root)
    shas = {(axis, c): SG.tree_sha(roots[axis], c) for axis, clips in SG.primaries(man).items() for c in clips}
    if bad := SG.reproduce(man, shas):
        raise SystemExit(f"[QUEUE_ROOT] the trees changed since the manifest was built: {bad}")
    return [(man_sha, axis, c, s) for (axis, c), s in sorted(shas.items())]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--manifest", type=Path, required=True, help="<manifests>/<hand>/manifest.json")
    ap.add_argument("--queue-root", type=Path, required=True)
    ap.add_argument("--data-root", type=Path, required=True, help="the root the manifest's tree_root is relative to")
    a = ap.parse_args()

    man, man_sha = SG.load_manifest(a.manifest)
    table = SG.frozen_path(a.queue_root, man["hand"], man_sha)
    if not table.is_file():
        rows = frozen_rows(man, man_sha, a.data_root)
        table.parent.mkdir(parents=True, exist_ok=True)
        table.write_text("\n".join("\t".join(r) for r in [SG.FROZEN_HEAD, *rows]) + "\n", encoding="utf-8")
    turnover = a.queue_root / SG.TURNOVER_TSV
    if not turnover.is_file():
        turnover.write_text("\t".join(SG.TURNOVER_HEAD) + "\n", encoding="utf-8")

    trained = SG.trained_of(a.queue_root, man, man_sha)  # the reader's own check of what was written
    SG.read_turnover(a.queue_root)
    print(f"[QUEUE_ROOT] {a.queue_root}: {man['hand']} manifest {man_sha[:12]} · {len(trained)} clips · {table.name}")


if __name__ == "__main__":
    main()
