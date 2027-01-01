"""Shared passive MuJoCo viewer lifecycle."""

import threading
from contextlib import contextmanager

import mujoco.viewer


@contextmanager
def inspection_viewer(model, data):
    """Wait for the passive viewer to release GLFW before interpreter shutdown."""
    existing = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(model, data)
    # MuJoCo 3.17 launches a daemon but Handle.close() only requests exit.
    workers = [
        thread for thread in threading.enumerate() if thread not in existing and thread.daemon
    ]
    try:
        with viewer:
            yield viewer
    finally:
        for thread in workers:
            thread.join(timeout=5)
