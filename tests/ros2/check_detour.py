"""Verify exported MoveIt detours with MuJoCo contact detection."""
from pathlib import Path
import sys

import mujoco as mj
import numpy as np


def verify(path: Path) -> None:
    """Check the direct midpoint and every exported sample against the test cube."""
    root = Path(__file__).resolve().parents[2]
    spec = mj.MjSpec.from_file(str(root / "external/mujoco_menagerie/franka_emika_panda/panda.xml"))
    spec.worldbody.add_geom(name="block", type=mj.mjtGeom.mjGEOM_BOX,
                            pos=[.675, 0, .5], size=[.01]*3)
    model = spec.compile()
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("home").id)
    block = model.geom("block").id
    names = path.read_text().splitlines()[0].split()
    samples = np.loadtxt(path, skiprows=1, ndmin=2)
    assert len(samples) > 2 and names == [f"joint{i}" for i in range(1, 8)]

    def collision(q: np.ndarray) -> bool:
        data.qpos[:7] = q
        mj.mj_forward(model, data)
        return any(block in contact.geom for contact in data.contact)

    assert collision((samples[0] + samples[-1]) / 2), "Direct midpoint should hit the cube"
    for index, q in enumerate(samples):
        assert not collision(q), f"Blocked detour at sample {index}"
    print(f"PASS MuJoCo confirmed clearance at {len(samples)} samples")


if __name__ == "__main__":
    verify(Path(sys.argv[1]))
