"""Exercise MoveIt with obstructions in a disposable copy of the workcell."""

import json
import subprocess
import sys
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET


def check(folder: Path) -> None:
    """Verify rejection at the goal and avoidance or rejection along a route."""
    scene = folder / "cell.json"
    cell = json.loads(scene.read_text())
    assert cell["frame"] == "link0" and len(cell["shapes"]) == 71
    obstacle = dict(kind="box", position=[0.592, 0, 0.411], scale=[0.1] * 3, xyzw=[0, 0, 0, 1])
    cell["shapes"].append(obstacle)

    def plan(target: str) -> subprocess.CompletedProcess[str]:
        scene.write_text(json.dumps(cell))
        return subprocess.run(
            [
                "./build/planner",
                str(folder),
                "home",
                target,
                "--ros-args",
                "--params-file",
                "config/ompl.yaml",
            ],
            capture_output=True,
            text=True,
            timeout=20,
        )

    def expect_collision(target: str) -> None:
        result = plan(target)
        assert result.returncode == 1 and f"Collision at {target}" in result.stderr, result.stderr
        print(f"PASS collision at {target}")

    expect_collision("inspection")

    # The straight joint-space path passes through this pose. A 2 cm cube
    # intersects the hand there while both reference poses remain clear.
    file = folder / "panda.srdf"
    srdf = ET.parse(file)
    home = srdf.find("group_state[@name='home']")
    goal = srdf.find("group_state[@name='inspection']")
    assert home is not None and goal is not None
    midpoint = deepcopy(home)
    midpoint.set("name", "midpoint")
    angles = {j.attrib["name"]: float(j.attrib["value"]) for j in goal}
    for joint in midpoint:
        q = float(joint.attrib["value"])
        joint.set("value", str((q + angles[joint.attrib["name"]]) / 2))
    srdf.getroot().append(midpoint)
    srdf.write(file)
    obstacle.update(position=[0.675, 0, 0.5], scale=[0.02] * 3)
    expect_collision("midpoint")
    result = plan("inspection")
    if result.returncode == 0:
        assert "PASS panda_arm home -> inspection" in result.stdout
        (folder / "path.txt").rename(folder / "detour.txt")
        print("PASS planned around blocked midpoint")
    else:
        assert result.returncode == 1 and any(
            message in result.stderr
            for message in ("OMPL planning failed", "Collision along planned path")
        ), result.stderr
        print("PASS rejected blocked route")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
