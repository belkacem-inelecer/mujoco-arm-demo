# Configure a standalone inspection

The eight-mark PASS rule in the project README describes the default fixture. With a custom configuration, PASS requires the count selected by `task.expected_marks`.

Install the updated requirements, including PyYAML, in the project environment. Use [the defaults](../config/defaults.yaml) as a reference. Keep custom settings in a separate YAML file. For example, save the following as `trial.yaml`.

```yaml
controller:
  period: 9
task:
  dwell: 4
  expected_marks: 6
scene:
  marks: 6
```

From the project root run the following in an environment with a working renderer. Snapshot mode writes the two PNGs in the current directory.

```bash
python main.py --config trial.yaml --snapshot
python main.py --config trial.yaml --snapshot --set task.expected_marks=8
```

Expect six of six marks and PASS, then six of eight and REVIEW. The expected count is independent of the physical fixture. Changing the acceptance rule should never add paint marks.

## Precedence and replay

1. The checked-in defaults supply all fields.
2. An optional `--config` YAML mapping replaces the specified fields. Unknown and duplicate keys fail.
3. Repeat `--set section.field=value` as needed. Values use YAML scalar syntax. The last assignment wins.
4. The original `--missing-mark` flag always forces the missing-mark fixture.

Each accepted launch writes the resolved settings before stepping to a unique `runs/inspection-*/config.yaml` under the working directory. Supply the recorded file to `--config` to replay the settings with the same code and model revision. Choose snapshot, duration and viewer options again. A write failure prevents motion. These files are ignored by Git.

A run uses immutable settings. Editing a YAML file affects only subsequent launches. No live updates or ROS parameters are enabled in this standalone version.

## Supported settings

| Field | Meaning and constraints |
| --- | --- |
| robot.name, robot.angle_unit | The current adapter accepts only panda and rad. |
| controller.time_unit | Only s (seconds). |
| controller.travel | Duration of each approach and return, at least one simulation step. |
| controller.period | Full cycle, strictly longer than twice travel. |
| controller.joint2_offset, joint4_offset, joint6_offset | Radians relative to the model's home controls. Endpoints must satisfy joint and actuator position bounds. Changing offsets may change the viewing direction. |
| scene.marks | Number of equally spaced fixture positions, 1–20. Larger counts would overlap the 28 mm pads on a 91 mm radius. |
| scene.missing_mark | Boolean. Omit paint on the first position. |
| task.camera_frame | Only wrist is supported for this detector. |
| task.dwell | Capture time measured from cycle start, between travel and period minus travel inclusive. Capture uses the nearest simulation tick, including during live display. |
| task.expected_marks | Integer from 1 to 20 used for both the verdict and live overlay. |

These checks constrain the commanded positions. They do not guarantee collision clearance, tracking accuracy or velocity limits. Use simulation only. The existing [regression checks](REGRESSION_BASELINE.md) still exercise the original defaults. Run `python -m unittest -v tests.test_configuration` for override, replay, validation and immutability tests.

## Robot selection

Run `python3 main.py --snapshot --set robot.name=panda` from the repository
root with the simulation environment active. The MoveIt preview uses the same
default profile. Panda is the only installed workcell. The two-axis model in
`tests/test_robot.py` exercises the adapter independently of the inspection controller.

[The Panda profile](../shared/models/panda.yaml) lists the base and tool body
names, wrist camera translation in tool coordinates (metres), and one row per
hinge from base to tool. Each row gives the joint name, position actuator name
and lower and upper bounds in radians. Bounds can narrow the MuJoCo limits.
The adapter checks the complete chain and actuator connections before startup.
The gripper branches are outside this chain. Controller offsets 2, 4 and 6
refer to one-based chain positions, independent of actuator storage order.

Run `python3 -m unittest tests.test_robot` to check mapping and launch rejection.
