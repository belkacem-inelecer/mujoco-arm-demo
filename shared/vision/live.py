"""Live MuJoCo camera windows and optional simulation-time recordings."""

import ctypes
import sys
import time
from datetime import datetime
from pathlib import Path

from shared.configuration import DEFAULT

# Optional local Ubuntu libraries for minimal WSL installations.
_lib = Path(sys.prefix) / "qtdeps/usr/lib/x86_64-linux-gnu"
if _lib.is_dir():
    for name in ("libICE.so.6", "libSM.so.6"):
        ctypes.CDLL(str(_lib / name))

import cv2  # noqa: E402

CAMERAS = {"front": "Panda - Workcell", "wrist": "Panda - Wrist"}
FPS = 12.5


class LiveFeeds:
    """Display live camera windows and optionally record simulation frames."""

    def __init__(self, record, expected_marks=DEFAULT.task.expected_marks):
        """Prepare frame counters, display timing, and optional recording paths."""
        """
        - Prepare frame counters and the display timer.
        - Choose a timestamped output folder if recording is enabled.
        """
        self.expected_marks = expected_marks
        self.writers = {}
        self.frames = 0
        self.rate = 0.0
        self.start = time.monotonic()
        self.next_frame = 1 / FPS
        self.folder = (
            Path("recordings") / datetime.now().strftime("%Y%m%d-%H%M%S-%f") if record else None
        )

    def __enter__(self):
        """Open camera windows and requested video writers."""
        """
        - Open the front and wrist camera windows.
        - Set up video files if requested and clean up if setup fails.
        """
        try:
            if self.folder:
                self.folder.mkdir(parents=True)
                print("Recording to", self.folder, flush=True)
            for i, (camera, title) in enumerate(CAMERAS.items()):
                cv2.namedWindow(title, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(title, 480, 360)
                cv2.moveWindow(title, 30 + 500 * i, 60)
                if self.folder:
                    path = self.folder / f"{camera}.avi"
                    writer = cv2.VideoWriter(
                        str(path),
                        cv2.VideoWriter_fourcc(*"MJPG"),  # type: ignore[attr-defined]
                        FPS,
                        (640, 480),
                    )
                    if not writer.isOpened():
                        raise RuntimeError(f"Cannot open {path}")
                    self.writers[camera] = writer
            return self
        except Exception:
            self.close()
            raise

    def update(self, renderer, data):
        """Render due camera views and return whether the user keeps them open."""
        """
        - Render both views when the next frame is due.
        - Show FPS, highlight wrist marks, and optionally record the frames.
        - Return False when the user requests a stop.
        """
        from shared.vision.camera import find_marks

        if data.time + 1e-9 >= self.next_frame:
            self.next_frame += 1 / FPS
            now = time.monotonic()
            self.frames += 1
            if now - self.start >= 1:
                self.rate = self.frames / (now - self.start)
                self.start, self.frames = now, 0
            for camera, title in CAMERAS.items():
                renderer.update_scene(data, camera=camera)
                rgb = renderer.render()
                frame = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                label = f"{camera.upper()}   {self.rate:.1f} FPS"
                if camera == "wrist":
                    marks = find_marks(rgb)
                    for x, y, w, h in marks:
                        cv2.rectangle(
                            frame, (x - 3, y - 3), (x + w + 3, y + h + 3), (60, 240, 80), 2
                        )
                    label += f"   Visible marks: {len(marks)}/{self.expected_marks}"
                cv2.rectangle(frame, (0, 450), (640, 480), (35, 25, 15), -1)
                cv2.putText(
                    frame,
                    label,
                    (12, 471),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )
                cv2.imshow(title, frame)
                if self.folder:
                    self.writers[camera].write(frame)
        key = cv2.waitKey(1) & 255
        return key not in (27, ord("q")) and all(
            cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) >= 1 for title in CAMERAS.values()
        )

    def close(self):
        """Release video writers and close all camera windows."""
        """
        - Finish writing any recorded videos.
        - Close the OpenCV windows.
        """
        for writer in self.writers.values():
            writer.release()
        cv2.destroyAllWindows()

    def __exit__(self, *exc):
        """Close the live display while allowing errors to propagate."""
        """
        - Run cleanup when the live session ends, even after an error.
        - Let any error propagate to the caller.
        """
        self.close()
