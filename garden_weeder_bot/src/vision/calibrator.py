import cv2
import numpy as np
from typing import Tuple


class VisionCoordinateCalibrator:
    """
    Maps pixel coordinates to physical centimeter coordinates using a
    homography derived from known checkerboard corner positions.
    """

    def __init__(self, px_to_cm: float = 0.12, offset_x_cm: float = 5.0, offset_y_cm: float = 0.0):
        self.px_to_cm = px_to_cm
        self.offset_x_cm = offset_x_cm
        self.offset_y_cm = offset_y_cm
        self._homography: np.ndarray | None = None

    # ------------------------------------------------------------------
    # Simple linear mapping (no calibration board required)
    # ------------------------------------------------------------------

    def pixel_to_cm(self, px: float, py: float) -> Tuple[float, float]:
        """Convert a pixel (px, py) to workspace centimetres."""
        x_cm = px * self.px_to_cm + self.offset_x_cm
        y_cm = py * self.px_to_cm + self.offset_y_cm
        return round(x_cm, 3), round(y_cm, 3)

    # ------------------------------------------------------------------
    # Homography-based mapping (calibrate with a known checkerboard)
    # ------------------------------------------------------------------

    def calibrate_from_checkerboard(self, frame: np.ndarray, board_size: Tuple[int, int] = (7, 5),
                                    square_size_cm: float = 2.54) -> bool:
        """
        Detect an (inner-corner) checkerboard in *frame* and compute the
        perspective homography mapping pixels to centimetres.
        Returns True on success.
        """
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, board_size)
        if not found:
            return False

        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
        )

        cols, rows = board_size
        obj_pts = np.array(
            [[c * square_size_cm, r * square_size_cm] for r in range(rows) for c in range(cols)],
            dtype=np.float32,
        )

        self._homography, _ = cv2.findHomography(corners.reshape(-1, 2), obj_pts)
        return self._homography is not None

    def warp_pixel_to_cm(self, px: float, py: float) -> Tuple[float, float]:
        """Apply stored homography to a single pixel point."""
        if self._homography is None:
            raise RuntimeError("Homography not set — call calibrate_from_checkerboard first.")
        pt = np.array([[[px, py]]], dtype=np.float32)
        result = cv2.perspectiveTransform(pt, self._homography)
        x_cm, y_cm = float(result[0, 0, 0]), float(result[0, 0, 1])
        return round(x_cm, 3), round(y_cm, 3)


# Backward-compatible alias
PixelCalibrator = VisionCoordinateCalibrator
