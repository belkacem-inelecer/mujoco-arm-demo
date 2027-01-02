# Dual-mode MVP validation

Issue #27 validates the public `/mrp/inspect` action through the Mathematical and MoveIt images. Run each Docker check from the repository root:

```bash
bash tests/docker/ci.sh mathematical
bash tests/docker/ci.sh moveit
```

Each check builds its image and runs the installed ROS package checks. The Mathematical image runs the ROS action suite and the standalone Python suite. The MoveIt image checks forward and reverse plans, blocked and detour paths, controller execution, and the inspection action suite.

## Acceptance evidence

| Requirement | Automated evidence | Expected result |
| --- | --- | --- |
| Normal inspection in each mode | `tests/ros2/test_inspection.py::test_both_modes_and_ownership` | `/mrp/inspect` returns `PASS`, 8 marks, and measured joints return home. |
| Missing-mark fault verdict | `tests/ros2/test_inspection.py::test_missing_mark_reports_review_in_each_mode` | Both modes return `REVIEW` with 7 marks. MoveIt accepts this camera-only fault setting; other non-default planner settings remain rejected. |
| Cancellation and safe hold in each mode | `tests/ros2/test_inspection.py::test_cancel_and_reuse` | Mathematical and MoveIt goals are canceled, the hold is confirmed, measured velocity settles, and a later goal succeeds in each mode. |
| Competing inspection goal | `tests/ros2/test_inspection.py::test_both_modes_and_ownership` | A second `/mrp/inspect` goal is rejected while the first owns execution. |
| Collision and detour paths | `tests/ros2/check-moveit.sh` and `tests/ros2/test_control.py::test_moveit_execution` | Collision states are rejected and planned/executed paths remain clear of unintended contact. |
| Headless startup | `tests/docker/test-compose.sh` | Mathematical and MoveIt headless services reach their expected log verdicts. |

## RViz2 manual check

Start the MoveIt GUI service on a host with a working display:

```bash
docker compose up moveit
```

Confirm RViz2 opens, the Panda and workcell geometry are visible, and the preview traverses home and inspection. Save a screenshot with the PR evidence. Headless CI cannot verify a rendered window; it checks the planner, action and headless service logs instead.

Record the two `tests/docker/ci.sh` outputs, the RViz screenshot, and any display limitation in the issue or pull request. Do not mark Docker verification complete until both commands finish successfully.
