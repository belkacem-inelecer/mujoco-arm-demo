# GitHub issue ownership

Assign every issue you create in this repository to `belkacem-inelecer`. Include `--assignee belkacem-inelecer` when using `gh issue create`. For API-created tickets include the account in the assignees list. Preserve existing assignees and verify assignment after creation.

## Development workspace and branch workflow

Do all repository development in `/home/bbekkour/mujoco-arm-demo`. Before implementing an issue or feature, create and check out its dedicated branch from `main` in this repository. Do not implement in a `/tmp` checkout or worktree unless the user explicitly asks for one. Preserve existing uncommitted user changes; never reset, overwrite, or move them to make room for a task.

## Test organization

Keep test files under `tests/`. Put ROS-specific tests in `tests/ros2/` and Docker verification scripts in `tests/docker/`.

This includes standalone verification tools, smoke-test packages, test fixtures, test benches and CI check scripts. Keep runtime validation with its application. Update build references, Docker paths and documentation whenever a check moves.

## Docker verification

When Docker verification is needed, give the user the exact commands to run from the repository root. Use `bash tests/docker/ci.sh mathematical` or `bash tests/docker/ci.sh moveit` for the relevant mode. Each script runs its tests after a successful build.

The user runs the commands. Do not start, monitor or wait for Docker builds or tests. Continue independent work and ask the user to report when the commands finish, including the output of any failure. Mark verification as pending until the user reports the results.
