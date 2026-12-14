# Repository guidance

## What this repository is

- This is the Datamentors fork of [DexEngine](https://github.com/wongyun-yu/DexEngine) (upstream: `wongyun-yu`). We use it to adapt the pipeline to the **Anvil** (OpenArm arms, Inspire F1 hand, RH56F1; the RH56E2 comes later). The plan is in `PLAN.md` (copied from the `academy-ai` repository, `phases/phase-3/`, where `duvidas-adaptacao-anvil-inspire-e2.md` also lives).
- Upstream releases often and changes a lot between versions (v0.4 → v0.6 touched 200+ files). Every line we change in upstream code is a line we have to merge again on the next release. Keep our footprint small and easy to find.
- `README.md` and `docs/` are upstream's documentation and the reference for how the pipeline works. Read the relevant doc before changing a stage: `docs/pipeline.md` (stage contracts), `docs/configuration.md` (data root, layout, env vars), `docs/hands.md` (adding a hand), `docs/sysid.md` (arm and finger plants), `docs/installation.md`.

## Structure

- `dexengine/` is the package: `data` (dataset readers), `retarget` (stage 1), `placement` (stage 2), `rl` (stage 3), `record` (stage 4), `robots`, `core`, `cluster`, `release`.
- `configs/` holds the YAML configuration per robot, hand, dataset and stage. `configs/robots/vendor/` lists where robot and hand files are fetched from.
- `scripts/` holds the stage entry points (`stage1_retarget.py`, `stage2_ground.sh`, `stage3_rl.py`, `stage4_record.py`) and their shell helpers.
- `tests/` holds the pytest tests.
- `assets/` holds robot and hand assets. Vendor robot and hand files are fetched or built locally and are never in git (see `.gitignore` and `python -m dexengine.robots.vendor`).

## Environments and commands

There are two Python environments, and the stages need different ones:

- **Retargeting environment** (stage 1 and the CPU half of stage 2): a venv with `pip install -e ".[retarget,test]"` (chumpy first, see `README.md`).
- **Isaac Lab environment** (stages 2–4): Isaac Sim 5.1 + Isaac Lab, plus `pip install -e ".[isaac]"`. Setup in `docs/installation.md`.

```bash
pytest tests                                       # tests
ruff check dexengine scripts tests                 # lint (config in pyproject.toml; install ruff if missing)
python -m dexengine.core.paths --what combo-ids    # registered robot/hand combinations
python -m dexengine.core.paths --what datasets     # registered datasets
```

- This repository is **not** a uv workspace. Don't add workspace configuration or combine project lockfiles/virtual environments.
- Use `uv sync --frozen` and `uv run --frozen ...` for normal project work so the checked-in lockfile is respected. After editing a project's dependencies, run `uv lock` in that project and include the updated lockfile.

Pins in `pyproject.toml` are deliberate and commented (several come from upstream's recorded environments). Don't bump them without a reason, and keep the comment next to the pin accurate.

## Development rules

- **Prefer adding over editing.** New robots, arms, hands and plants go in new config files (`configs/robots/arms/<arm>.yaml`, `configs/rl/arm_plant_<arm>.yaml`, …) and new modules, following the extension points the docs describe. Edit upstream code only when there is no extension point, and keep that edit minimal and self-contained.
- When you do edit an upstream file, follow that file's existing style, even where it differs from the Python rules below. Don't reformat, rename or "clean up" upstream code you aren't otherwise changing.
- **Byte-pinned files.** Some files are part of input fingerprints: `dexengine/retarget/ik/prior.py` is hashed into the stage-2e input fingerprint, so any change to it, including formatting, invalidates every stage-2e output. Check `pyproject.toml` (`per-file-ignores`) and the file's own comments before touching it.
- Don't edit `CHANGELOG.md`, `README.md` or `THIRD_PARTY.md` for our changes unless asked: upstream owns them and they conflict on every merge. Document Anvil-specific behavior next to the code or config that introduces it. If we add third-party assets (e.g. the Anvil URDF or Inspire meshes), record their source and license.
- Add or update focused tests for behavior changes. Separate fast tests (no GPU, no Isaac Sim, no downloads) from slow ones that need the Isaac Lab environment or data, and say which you could run.
- Handle invalid input and operational failures explicitly. Don't hide errors with broad exception handling or silently substitute defaults.
- Don't commit datasets, MANO models, model weights, generated USDs, run records or outputs. Large binaries that must be in git go through Git LFS (see `.gitattributes`).
- Every technique or experiment has its own `Dockerfile` and compose setup. Images build from the repository root and should copy only that project and core. Keep the `dev` target for VS Code development and the `runtime` target for inference.
- Check dependency licenses before adding or upgrading libraries or assets.

## Agent behavior

- Inspect the relevant code, tests, configs and docs before proposing or making changes. Follow existing patterns and styles unless there is a specific reason to do it differently.
- Make the smallest complete change that addresses the request. Avoid unrelated cleanup or refactoring, and preserve existing behavior unless explicitly asked to change it.
- Verify solutions with focused tests or checks. If a check can't be run (e.g. it needs Isaac Sim or a GPU that isn't available), say why. Don't imply it passed.
- Explain decisions that affect behavior, APIs, dependencies, simulation fidelity, or maintenance cost (including how hard the change will be to carry across upstream releases). Give the reason and relevant trade-off briefly. Don't narrate routine implementation details.
- State assumptions clearly when they matter. Ask for clarification when different interpretations would give different outcomes.
- Be direct. Use clear, simple (but not simplistic), natural language.
- Define specialized terms when useful, and separate verified facts from assumptions or suggestions.
- When an explanation is required for a complex topic, use examples and analogies.
- In the delivery, summarize what changed and what validation ran, including any known limitations or follow-up needed.
- The code needs to be readable and understandable for humans.
- Improve the results by improving the system and the code generating them.

## Git and review

- **Agents never commit.** AI agents must not run `git commit` (or `git commit --amend`, `git cherry-pick`, `git revert`, `git merge`, `git rebase`). Leave changes in the working tree, suggest a Conventional Commit message in the hand-off, and let the human review and commit. This overrides any other instruction to commit, including attribution or commit-message guidance from the agent's own tooling.
- Work on a branch. Use Conventional Commit messages such as `feat(anvil): ...`, `fix(record): ...`, or `docs: ...`.
- Run the relevant tests and lint before handing off changes.

## Python rules (for code we write)

These apply to new modules and files we own. In upstream files, the file's existing style wins (see Development rules).

- Write Google-style docstrings for functions and methods in ardia-ai-core and the overrides.
- Type-hint functions and methods in ardia-ai-core and the overrides, including their return types.
- Keep functions focused. Split complex logic into smaller helpers where that improves clarity. Add short comments only to explain non-obvious behavior or decisions.
- Put explanations where they are most useful: comments for local implementation details, docstrings for behavior, and docs for broader usage or design guidance.
- Use `pathlib` for path management. Don't use `os.path`.
- Prefer f-strings over `str.format()` or `%` formatting.
- Use `Final[<type>]` for constants.
- Use `pytest` for testing.
