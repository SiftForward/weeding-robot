import logging
import threading
import time
from typing import Optional, Tuple

import cv2

log = logging.getLogger(__name__)

# Hailo-8L SDK is installed on-device via `sudo apt install hailo-all`.
# It is intentionally absent from requirements.txt (not pip-installable on
# the dev machine). The detector falls back to mock mode without it.
try:
    from hailo_platform import (
        HEF,
        VDevice,
        FormatType,
        InputVStreamParams,
        OutputVStreamParams,
    )
    HAILO_AVAILABLE = True
except ImportError:
    HAILO_AVAILABLE = False
    log.warning("hailo_platform not found — HailoWeedDetector will run in mock mode.")


Detection = Tuple[float, float, float]  # (centroid_x_px, centroid_y_px, confidence)


class HailoWeedDetector:
    """
    Runs weed detection on the Hailo-8L hardware accelerator in a background
    thread.  Exposes the highest-confidence Class-0 (Weed) detection above the
    confidence threshold via the thread-safe `latest_detection` property.

    Falls back to a synthetic mock loop when hailo_platform is not installed
    (development machines, CI).

    Requires firmware update: Arduino must send "RETRACTING\\n" after arm
    sequence completes so the state machine can return to SEARCH.
    """

    WEED_CLASS_ID = 0

    def __init__(
        self,
        model_path: str = "models/weeds.hef",
        confidence_threshold: float = 0.85,
        camera_index: int = 0,
        mock_interval_s: float = 5.0,
    ):
        self._model_path = model_path
        self._confidence_threshold = confidence_threshold
        self._camera_index = camera_index
        self._mock_interval_s = mock_interval_s

        self._detection: Optional[Detection] = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    @property
    def latest_detection(self) -> Optional[Detection]:
        with self._lock:
            return self._detection

    def start(self) -> None:
        self._stop_event.clear()
        target = self._run_hailo if HAILO_AVAILABLE else self._run_mock
        self._thread = threading.Thread(
            target=target, daemon=True, name="HailoDetector"
        )
        self._thread.start()
        mode = "Hailo-8L" if HAILO_AVAILABLE else "mock"
        log.info(f"HailoWeedDetector started ({mode} mode).")

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        log.info("HailoWeedDetector stopped.")

    # ------------------------------------------------------------------
    # Hailo-8L inference loop (target hardware)
    # ------------------------------------------------------------------

    def _run_hailo(self) -> None:
        import numpy as np

        hef = HEF(self._model_path)
        with VDevice() as device:
            network_group = device.configure(hef)[0]
            ng_params = network_group.create_params()
            in_params = InputVStreamParams.make(network_group, format_type=FormatType.FLOAT32)
            out_params = OutputVStreamParams.make(network_group, format_type=FormatType.FLOAT32)

            cap = cv2.VideoCapture(self._camera_index)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

            input_shape = hef.get_input_vstream_infos()[0].shape  # (H, W, C)

            with network_group.activate(ng_params):
                with network_group.get_input_vstreams(in_params) as ins, \
                     network_group.get_output_vstreams(out_params) as outs:
                    while not self._stop_event.is_set():
                        ret, frame = cap.read()
                        if not ret:
                            continue
                        blob = cv2.resize(frame, (input_shape[1], input_shape[0]))
                        blob = (blob.astype(np.float32) / 255.0)[np.newaxis]
                        ins[0].write(blob)
                        raw = outs[0].read()
                        self._parse_detections(raw, frame.shape)

            cap.release()

    def _parse_detections(self, raw_output, frame_shape) -> None:
        """Parse flat [N, 6] tensor: (x1, y1, x2, y2, conf, class_id) normalised."""
        import numpy as np

        frame_h, frame_w = frame_shape[:2]
        best: Optional[Detection] = None

        for det in raw_output.reshape(-1, 6):
            x1, y1, x2, y2, conf, cls = det
            if int(cls) == self.WEED_CLASS_ID and conf >= self._confidence_threshold:
                if best is None or conf > best[2]:
                    cx = float((x1 + x2) / 2 * frame_w)
                    cy = float((y1 + y2) / 2 * frame_h)
                    best = (cx, cy, float(conf))

        with self._lock:
            self._detection = best

    # ------------------------------------------------------------------
    # Mock inference loop (development / CI)
    # ------------------------------------------------------------------

    def _run_mock(self) -> None:
        import random

        while not self._stop_event.is_set():
            # Idle for mock_interval_s, then synthesise one detection event
            self._stop_event.wait(self._mock_interval_s)
            if self._stop_event.is_set():
                break

            cx = random.uniform(200, 440)
            cy = random.uniform(150, 330)
            conf = random.uniform(self._confidence_threshold, 1.0)
            log.debug(f"[mock] Weed @ ({cx:.0f}, {cy:.0f}) conf={conf:.2f}")

            with self._lock:
                self._detection = (cx, cy, conf)

            # Hold the detection for 1 s so main loop has time to consume it
            self._stop_event.wait(1.0)

            with self._lock:
                self._detection = None


# ------------------------------------------------------------------
# Legacy entry point (pre-state-machine wiring)
# ------------------------------------------------------------------

def run_vision_loop():
    """Original monolithic vision loop retained for reference."""
    import serial
    from src.kinematics.ik_solver import InverseKinematicsSolver

    ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
    time.sleep(2)

    ik = InverseKinematicsSolver(l1=20.0, l2=15.0)
    px_to_cm_ratio = 0.12
    camera_offset_x = 5.0

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print("[INFO] Target visual tracking routine active...")
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break

        has_target = True
        if has_target:
            x_min, y_min, x_max, y_max = 280, 200, 360, 280
            cx = x_min + (x_max - x_min) // 2
            cy = y_min + (y_max - y_min) // 2
            physical_x = (cx * px_to_cm_ratio) + camera_offset_x
            physical_y = cy * px_to_cm_ratio
            theta1, theta2 = ik.solve_planar_angles(physical_x, physical_y)
            if theta1 is not None:
                ser.write(f"ARM:{theta1},{theta2}\n".encode('utf-8'))

        cv2.imshow('Robot Vision Core', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    run_vision_loop()
