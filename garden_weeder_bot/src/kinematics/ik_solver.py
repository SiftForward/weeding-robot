import math
from typing import Tuple, Optional


class InverseKinematicsSolver:
    def __init__(self, l1: float = 20.0, l2: float = 15.0):
        """
        Manages coordinate translation for a 2-DOF planar robot arm.
        Lengths l1 and l2 are specified in centimeters.
        """
        self.l1 = l1
        self.l2 = l2

    def solve_planar_angles(self, x: float, y: float) -> Tuple[Optional[float], Optional[float]]:
        """
        Calculates required base (theta1) and elbow (theta2) angles in degrees.
        Returns (None, None) if target is outside physical workspace boundary.
        """
        target_dist = math.sqrt(x**2 + y**2)
        if target_dist > (self.l1 + self.l2) or target_dist < abs(self.l1 - self.l2):
            return None, None

        # Calculate Theta 2 (Elbow Joint) via Law of Cosines
        cos_theta2 = (x**2 + y**2 - self.l1**2 - self.l2**2) / (2 * self.l1 * self.l2)
        cos_theta2 = max(-1.0, min(1.0, cos_theta2))  # numerical stability bound

        theta2_rad = math.acos(cos_theta2)
        theta2_deg = math.degrees(theta2_rad)

        # Calculate Theta 1 (Base Joint)
        theta1_rad = math.atan2(y, x) - math.atan2(
            self.l2 * math.sin(theta2_rad),
            self.l1 + self.l2 * math.cos(theta2_rad)
        )
        theta1_deg = math.degrees(theta1_rad)

        return round(theta1_deg, 2), round(theta2_deg, 2)
