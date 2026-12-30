# GitHub issue ownership

Assign every issue you create in this repository to `belkacem-inelecer`. Include `--assignee belkacem-inelecer` when using `gh issue create`. For API-created tickets include the account in the assignees list. Preserve existing assignees and verify assignment after creation.

## Test organization

Keep test files under `tests/`. Put ROS-specific tests in `tests/ros2/` and Docker verification scripts in `tests/docker/`.

This includes standalone verification tools, smoke-test packages, test fixtures, test benches and CI check scripts. Keep runtime validation with its application. Update build references, Docker paths and documentation whenever a check moves.
