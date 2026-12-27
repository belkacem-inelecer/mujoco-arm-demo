"""Resolve the standalone inspection settings once, before starting a run."""
from dataclasses import asdict, dataclass
from math import isfinite
from pathlib import Path
from tempfile import mkdtemp
from typing import get_type_hints

import yaml

# Independent of profile contents so a shortened chain cannot shift commands.
ARM_JOINT_COUNTS = {"panda": 7}


@dataclass(frozen=True)
class Robot:
    name: str
    angle_unit: str


@dataclass(frozen=True)
class Controller:
    time_unit: str
    travel: float
    period: float
    joint2_offset: float
    joint4_offset: float
    joint6_offset: float

    def joint_offsets(self) -> tuple[tuple[int, float], ...]:
        return ((2, self.joint2_offset), (4, self.joint4_offset), (6, self.joint6_offset))


@dataclass(frozen=True)
class Scene:
    marks: int
    missing_mark: bool


@dataclass(frozen=True)
class Task:
    camera_frame: str
    dwell: float
    expected_marks: int


@dataclass(frozen=True)
class Settings:
    robot: Robot
    controller: Controller
    scene: Scene
    task: Task


class SettingsLoader(yaml.SafeLoader):
    """Forbid silent overwrites in a single YAML mapping."""

    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep)
        if len(mapping) != len(node.value):
            raise ValueError(f"duplicate YAML key near line {node.start_mark.line + 1}")
        return mapping


def read_yaml(path: Path) -> dict:
    document = yaml.load(path.read_text(encoding="utf-8"), Loader=SettingsLoader)
    if not isinstance(document, dict):
        raise ValueError("configuration must be a mapping")
    return document


def parse(values: dict) -> Settings:
    for section, schema in get_type_hints(Settings).items():
        group = values[section]
        for field, kind in get_type_hints(schema).items():
            key = f"{section}.{field}"
            value = group[field]
            if kind is float:
                if type(value) not in (float, int) or not isfinite(value):
                    raise ValueError(f"{key} must be a finite number")
            elif type(value) is not kind:
                raise ValueError(f"{key} must be {kind.__name__}")
    robot = Robot(**values["robot"])
    controller = Controller(**values["controller"])
    scene = Scene(**values["scene"])
    task = Task(**values["task"])
    if robot.name not in ARM_JOINT_COUNTS:
        raise ValueError(f"Unknown robot.name: {robot.name}")
    if robot.angle_unit != "rad" or controller.time_unit != "s":
        raise ValueError("robot.angle_unit must be rad and controller.time_unit must be s")
    if task.camera_frame != "wrist":
        raise ValueError("task.camera_frame must be wrist for flange inspection")
    if controller.travel <= 0 or controller.period <= 2 * controller.travel:
        raise ValueError("controller.travel must be positive and controller.period > 2 * travel")
    if not controller.travel <= task.dwell <= controller.period - controller.travel:
        raise ValueError("task.dwell must be within the stationary inspection interval")
    # The 91 mm bolt circle must accommodate 28 mm diameter pads without overlap.
    if not 1 <= scene.marks <= 20:
        raise ValueError("scene.marks must be between 1 and 20")
    if not 1 <= task.expected_marks <= 20:
        raise ValueError("task.expected_marks must be between 1 and 20")
    return Settings(robot, controller, scene, task)


DEFAULT = parse(read_yaml(Path(__file__).resolve().parents[1] / "config/defaults.yaml"))


def resolve(path: Path | None, overrides: list[str], missing_mark: bool) -> Settings:
    """Apply a partial YAML file, ordered CLI settings and the legacy fault flag."""
    values = asdict(DEFAULT)
    if path:
        for section, patch in read_yaml(path).items():
            if section not in values or not isinstance(patch, dict):
                raise ValueError(f"invalid section: {section}")
            for key in patch:
                if key not in values[section]:
                    raise ValueError(f"unknown setting: {section}.{key}")
            values[section].update(patch)
    for override in overrides:
        key, separator, text = override.partition("=")
        group, _, field = key.partition(".")
        if not separator or group not in values or field not in values[group]:
            raise ValueError(f"expected section.field=value: {override}")
        values[group][field] = yaml.safe_load(text)
    if missing_mark:
        values["scene"]["missing_mark"] = True
    return parse(values)


def record(settings: Settings) -> None:
    """Write the effective settings to a new, replayable run directory."""
    root = Path("runs")
    root.mkdir(exist_ok=True)
    directory = Path(mkdtemp(prefix="inspection-", dir=root))
    (directory / "config.yaml").write_text(yaml.safe_dump(asdict(settings)), encoding="utf-8")
