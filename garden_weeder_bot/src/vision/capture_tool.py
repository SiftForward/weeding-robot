"""
src/vision/capture_tool.py

Data collection utility for the Raspberry Pi Global Shutter Camera.

Controls
--------
  c  — Capture current frame → dataset/raw_images/img_YYYYMMDD_HHMMSS.png
  q  — Release camera and exit

Run from garden_weeder_bot/:
    python -m src.vision.capture_tool

The Raspberry Pi Global Shutter Camera is accessed via picamera2 when
available (installed on-device via `sudo apt install -y python3-picamera2`).
Falls back to a standard V4L2 VideoCapture handle for development machines.
"""

import sys
from datetime import datetime
from pathlib import Path

import cv2

# picamera2 is an apt package on Raspberry Pi OS — not pip-installable on
# dev machines.  The tool falls back to cv2.VideoCapture without it.
try:
    from picamera2 import Picamera2
    _PICAMERA2 = True
except ImportError:
    _PICAMERA2 = False

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

PREVIEW_TITLE = "Garden Data Capture Workspace"
FRAME_WIDTH   = 640
FRAME_HEIGHT  = 480

# dataset/raw_images/ sits two levels above src/vision/ inside the project root
OUTPUT_DIR = Path(__file__).resolve().parents[2] / "dataset" / "raw_images"


# ---------------------------------------------------------------------------
# Camera abstraction
# ---------------------------------------------------------------------------

class GlobalShutterCamera:
    """
    Wraps the Raspberry Pi Global Shutter Camera (via picamera2) with a
    transparent fallback to cv2.VideoCapture for development machines.
    """

    def __init__(self, width: int = FRAME_WIDTH, height: int = FRAME_HEIGHT,
                 device_index: int = 0):
        self._width  = width
        self._height = height
        self._index  = device_index
        self._picam  = None
        self._cap    = None

    def open(self) -> None:
        if _PICAMERA2:
            self._picam = Picamera2()
            cfg = self._picam.create_preview_configuration(
                main={"size": (self._width, self._height), "format": "RGB888"}
            )
            self._picam.configure(cfg)
            self._picam.start()
            print("[camera] Raspberry Pi Global Shutter Camera opened via picamera2.")
        else:
            self._cap = cv2.VideoCapture(self._index)
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH,  self._width)
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            print("[camera] picamera2 not found — using cv2.VideoCapture (dev mode).")

    def read(self) -> tuple:
        """Return (ok: bool, frame: np.ndarray BGR)."""
        if self._picam is not None:
            frame = self._picam.capture_array()
            return True, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        if self._cap is not None:
            return self._cap.read()
        return False, None

    def release(self) -> None:
        if self._picam is not None:
            self._picam.stop()
            self._picam.close()
            self._picam = None
        if self._cap is not None:
            self._cap.release()
            self._cap = None


# ---------------------------------------------------------------------------
# Capture loop
# ---------------------------------------------------------------------------

def _timestamp_filename() -> str:
    return datetime.now().strftime("img_%Y%m%d_%H%M%S.png")


def run() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    camera = GlobalShutterCamera()
    camera.open()

    saved = 0
    print(f"[info] Saving frames to: {OUTPUT_DIR}")
    print("[info] Press 'c' to capture  |  'q' to quit")

    try:
        while True:
            ok, frame = camera.read()
            if not ok or frame is None:
                print("[error] Failed to read frame — check camera connection.")
                break

            cv2.imshow(PREVIEW_TITLE, frame)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('c'):
                filename = _timestamp_filename()
                dest = OUTPUT_DIR / filename
                cv2.imwrite(str(dest), frame)
                saved += 1
                print(f"[capture] Saved {filename}  (total: {saved})")

            elif key == ord('q'):
                print("[info] Quit requested — shutting down.")
                break

    finally:
        camera.release()
        cv2.destroyAllWindows()
        print(f"[info] Session ended. {saved} image(s) saved to {OUTPUT_DIR}")


# ---------------------------------------------------------------------------

if __name__ == "__main__":
    run()
