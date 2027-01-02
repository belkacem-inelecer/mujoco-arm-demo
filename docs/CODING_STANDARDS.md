# Modular Robotics Platform coding standards

Apply these conventions to new and modified project code in both workspaces. Keep unrelated formatting changes in separate pull requests. Exclude third-party sources, generated code, build output and lockfiles from formatting. Regenerate lockfiles with their package manager.

The standards apply to ongoing work. The four restructuring proposals in [backlog issue #76](https://github.com/belkacem-inelecer/mujoco-arm-demo/issues/76) are deferred until the roadmap is complete. See the [interactive architecture review](html/architecture-review-2026-12-30.html) for proposed refactorings. Open the HTML file in a browser.

## Standards by technology

| Area | Project convention | Selected tools |
| --- | --- | --- |
| Python | Python 3.12, PEP 8 naming, four spaces, double quotes and a 100-column target. Annotate public functions and describe public classes, methods and functions. | Ruff format and lint (E4, E7, E9, F, I, B, UP, D101, D102, D103, D107), mypy with checked untyped function bodies |
| C++ | C++17 and C++ Core Guidelines. Use RAII for resources, explicit ownership, two spaces and a 100-column target. Use PascalCase for types, snake_case for functions and variables. | clang-format with a ROS-compatible profile, clang-tidy with compiler, analyzer, bugprone and performance checks |
| ROS 2 | Follow Jazzy package conventions and REP 103 units and frames. Use lowercase snake_case graph names. Keep established message types, topics and action names stable. | ament_lint_auto in ament packages, with ament_lint_cmake and ament_xmllint. Use Ruff and clang-format as the sole source formatters. |
| Docker | Keep shared dependencies in the common stage and planner dependencies in their own targets. Pin base images by digest, use locked installs, run as a non-root user and keep the build context small. | Hadolint, Docker Compose configuration validation and both image tests |
| YAML | Two spaces, lowercase true and false, unique keys, explicit units and quoted strings where type inference is ambiguous. Validate application values as well as syntax. | yamllint with a 100-column warning, project configuration tests and Compose validation |
| Git | One issue per branch, focused commits, review the complete diff, squash after approval. Keep credentials and local editor paths out of Git. | pre-commit with pinned revisions for whitespace, end-of-file, merge conflicts, formatting and fast lint checks. Repeat checks in CI. |
| Documentation | Explain purpose, units, inputs, failure modes and examples at public interfaces. Use Python docstrings and Doxygen comments for C++. Document derivations and executable notebooks for new mathematical algorithms. | [Doxygen](DOXYGEN.md) for reference material, Markdown for guides and Jupyter for derivations |
| Project structure | Apply separation of concerns, SOLID and DRY. Group behavior that changes together. Give shared rules one owner. Introduce an abstraction when concrete callers benefit. | Architecture review, behavior tests and the [feature workflow](FEATURE_WORKFLOW.md) |

## Where code belongs

- Keep simulation, robot models, scenes, vision and task rules in `shared/`. Shared code must remain independent of either planner.
- Keep planner-specific algorithms and dependencies in `workspaces/mathematical/` or `workspaces/moveit/`. Keep ROS integration and robot descriptions in `ros2/`.
- Put every standalone test, verification tool, fixture and test bench under `tests/`. ROS checks belong in `tests/ros2/` and Docker checks in `tests/docker/`. Keep runtime input validation beside the behavior it protects.
- Preserve independent reference values in tests. Sharing a calculation with the code under test can conceal an error.

## Robotics review checklist

- [ ] Spell out the reference frame, joint order, units and clock. Use radians, metres and seconds. Distinguish measured states from targets and preview states.
- [ ] Check finite values, dimensions, joint bounds and time ordering. Report rejected goals clearly. Test missing or stale feedback when relevant.
- [ ] Preserve existing command and configuration contracts. Exercise both planners when changing shared models or ROS descriptions.
- [ ] Test observable behavior through public interfaces, including failure paths. Record the verification commands and results in the pull request.
- [ ] Update affected examples, build paths, Docker copies and documentation when moving files.

## Enforced checks

Install the pinned developer tools once in a Python 3.12 environment, then install the hooks:

```bash
python -m pip install -r requirements-dev.txt
pre-commit install --config config/development-tools/pre-commit.yaml
```

Run the same project quality gate used by CI from the repository root:

```bash
bash tests/quality/check.sh
```

This checks whitespace and merge markers, Ruff lint and formatting, public Python API docstrings, mypy, clang-format, yamllint, Hadolint, Compose configuration, and Doxygen generation. Clang-tidy runs in each ROS and MoveIt image build against the generated compilation database. Tool settings live in `config/development-tools/`. `README.md`, `main.py`, `pyproject.toml`, dependency files, and `.gitmodules` stay at the root because project commands and tools expect them there.

The ROS workspace enables the selected `ament_lint_cmake` and `ament_xmllint` checks for each package. Run the ROS regression and lint suites with:

```bash
cd ros2
pixi run test
```

The full local behavioral suites are:

```bash
MUJOCO_GL=egl .venv/bin/python -m unittest discover -v
bash tests/quality/check.sh
```

From the repository root with Docker available, the image verification commands are:

```bash
bash tests/docker/ci.sh mathematical
bash tests/docker/ci.sh moveit
```

The baseline for this rollout was 68 Python lint findings, 68 missing public API docstrings, 60 Python files needing formatting, 10 mypy errors, and two Dockerfile warnings. The implementation resolves those findings. Third-party, generated, build output and lockfiles stay outside formatter scope. Document justified exceptions beside the affected code.
