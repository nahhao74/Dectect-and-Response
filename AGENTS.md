# Repository Guidelines

## Project Structure & Module Organization

The repository is organized by pipeline stage. `1_AURA/` is the implemented ROS 2 Python package (`aura_data_acquisition`): application code lives in `aura_data_acquisition/`, pytest tests in `tests/`, runtime YAML in `config/` and `scenarios/`, and operational entry scripts in `scripts/`. Architecture and validation notes are under `docs/`; requirements are under `requirement/`. Generated and captured datasets live in `1_AURA/data/` and should not be edited by hand. `2_WISE/` and `3_AEGIS/` currently contain requirement documents for later stages.

## Code Navigation — Use Codegraph First

Five separate Codegraph indexes cover this pipeline and its PX4 dependency:

Use `$MODULE_ROOT` for the repository root and `$PX4_ROOT` for the PX4 checkout root.

| Scope | Index | `projectPath` |
|---|---|---|
| Repository root, excluding indexed stage folders | `.codegraph/` | omit it |
| `1_AURA/` | `$MODULE_ROOT/1_AURA/.codegraph/` | `$MODULE_ROOT/1_AURA` |
| `2_WISE/` | `$MODULE_ROOT/2_WISE/.codegraph/` | `$MODULE_ROOT/2_WISE` |
| `3_AEGIS/` | `$MODULE_ROOT/3_AEGIS/.codegraph/` | `$MODULE_ROOT/3_AEGIS` |
| `PX4-Autopilot/` | `$PX4_ROOT/.codegraph/` | `$PX4_ROOT` |

- Always call `codegraph_explore` first for indexed source code. It returns verbatim source, call paths, callers, and blast-radius information in one request.
- Pass the matching absolute `projectPath` when working inside a stage or PX4. Omit it only for repository-root code outside `1_AURA/`, `2_WISE/`, and `3_AEGIS/`.
- For “how does X work,” “where is Y defined,” “what calls Z,” flow tracing, or change impact, query `codegraph_explore` with the relevant symbols, file names, or a natural-language question.
- Do not use `Read`, `grep`, or `rg` to discover or read indexed source code. Fall back only for a specific detail Codegraph did not return, or for unindexed files such as Markdown, YAML, shell configuration, logs, and generated reports.
- After editing, honor any Codegraph staleness banner. Read only the listed pending files directly until the watcher re-indexes them.
- If Codegraph reports that a scope is not indexed, stop calling it for that scope and use normal repository tools. Do not initialize or upgrade an index unless explicitly requested.

## Build, Test, and Development Commands

Run ROS commands from the workspace root after sourcing ROS Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aura_data_acquisition
source install/setup.bash
colcon test --packages-select aura_data_acquisition
colcon test-result --verbose
```

For a quick package-only test cycle:

```bash
cd 1_AURA
python3 -m pytest -q
```

Validate runtime prerequisites with `ros2 run aura_data_acquisition aura_self_check --root "$PWD/1_AURA"` and `ros2 run aura_data_acquisition aura_preflight --profile smoke`. Use a smoke campaign before full data collection.


## Code style — ponytail

Apply the `ponytail` skill (lazy/minimal-solution bias — question whether the task needs to exist, stdlib/native before custom code, one line before fifty) to all code changes in this repo: writing, adding, refactoring, fixing, reviewing, or designing code, and choosing libraries or dependencies.

## Reasoning & Solution Design — karpathy-guidelines

Apply the `karpathy-guidelines` skill when writing, reviewing, refactoring, or designing code and model/pipeline changes. Think before coding: state material assumptions, identify the evidence-backed root cause, surface uncertainty and tradeoffs, and define a verifiable success criterion before implementation.

For non-trivial AURA/WISE/AEGIS model or pipeline problems:

1. Generate two or three technically plausible solution ideas.
2. Compare them against observability, detection latency, missed-event and false-alarm risk, data requirements, runtime cost, and implementation complexity.
3. Select the smallest solution supported by current evidence; record why alternatives were rejected or deferred.
4. Trace every changed line to the selected solution and add one focused acceptance check.

Do not let the simplicity bias suppress useful ideas. Explore alternatives first, then use `ponytail` to minimize the chosen implementation. Trivial mechanical edits do not require an alternatives analysis.

## Model Routing

- Use **GPT-5.6 SOL Medium** for work that needs rigorous reasoning: understand or assess model/pipeline structure, trace causes, design a solution, answer and solve problems, evaluate alternatives, and define an improvement or repair plan.
- Use **GPT-5.6 Terra High** to implement code from the user's request and the established SOL reasoning: make the smallest correct change, add the required focused regression test, and report the result.
- Do not implement a model/pipeline change until its SOL reasoning has established the intended behavior, affected contracts, and acceptance check. Straightforward mechanical edits do not need a separate SOL pass.


## Coding Style & Naming Conventions

Use Python 3 with four-space indentation, type hints, `pathlib.Path`, and small module-level functions consistent with the existing code. Name modules and functions `snake_case`, classes `PascalCase`, and constants `UPPER_SNAKE_CASE`. Keep ROS console entry points in `setup.py`; avoid duplicating shell wrappers. Preserve YAML field names and scenario IDs because they form data contracts. No formatter or linter is configured, so follow PEP 8 and keep imports grouped as standard library, third party, then local.

## Testing Guidelines

Tests use pytest and follow `tests/test_<behavior>.py` with functions named `test_<expected_behavior>`. Add one focused regression test for each non-trivial change. Prefer `tmp_path` for filesystem behavior and avoid depending on live PX4, Gazebo, or existing files in `data/` during unit tests.

## Commit & Pull Request Guidelines

No Git history is available in this checkout. Use short, imperative commit subjects such as `Fix duplicate timestamp accounting`, keeping each commit focused. Pull requests should explain the behavior change, list commands run, identify affected configuration or data contracts, and link the relevant requirement or issue. Include logs or report excerpts for collection-quality changes; screenshots are only useful for visual output.

## Data Safety

Treat `1_AURA/data/raw/` as immutable. Do not commit new campaign output, credentials, machine-specific paths, or large generated files. Verify that system power settings are restored after interrupted collection.
