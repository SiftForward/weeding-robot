"""
Weeding Robot — Master Execution Entrypoint
============================================
State machine that coordinates vision, kinematics, drivetrain, and serial
communication.  Run on the Raspberry Pi 5:

    python -m src.main

States
------
SEARCH          — Drive forward at patrol speed; poll detector for weeds.
THREAT_INTERCEPT — Halt tracks, solve IK, fire arm sequence, await RETRACTING.
"""

import logging
import sys
import time
from enum import Enum, auto

import serial

from src.communication.serial_tx import SerialTransmitter
from src.drivetrain.controller import TrackDrivetrainController
from src.kinematics.ik_solver import InverseKinematicsSolver
from src.vision.calibrator import VisionCoordinateCalibrator
from src.vision.detector import HailoWeedDetector

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s — %(message)s",
    stream=sys.stdout,
)
log = logging.getLogger("main")


# ------------------------------------------------------------------
# Tuning constants
# ------------------------------------------------------------------

SEARCH_SPEED_PWM = 90           # conservative patrol speed (0–255)
CONFIDENCE_THRESHOLD = 0.85     # minimum detection confidence for a threat
HANDSHAKE_TIMEOUT_S = 5.0       # seconds to wait for Arduino READY
RETRACTING_TIMEOUT_S = 10.0     # seconds to wait for Arduino RETRACTING
CONTROL_LOOP_HZ = 20            # state-machine tick rate


class RobotState(Enum):
    SEARCH = auto()
    THREAT_INTERCEPT = auto()


# ------------------------------------------------------------------
# Serial handshake
# ------------------------------------------------------------------

def _perform_handshake(tx: SerialTransmitter) -> bool:
    """
    Send PING and wait up to HANDSHAKE_TIMEOUT_S for Arduino to reply READY.
    Arduino firmware sends Serial.println("READY") at end of setup() and
    also in response to PING. Returns False but does not abort if it times out.
    """
    tx._write("PING\n")
    deadline = time.monotonic() + HANDSHAKE_TIMEOUT_S
    while time.monotonic() < deadline:
        response = tx.readline()
        if response == "READY":
            log.info("Serial handshake confirmed — Arduino READY.")
            return True
    log.warning("Handshake timed out — proceeding without READY confirmation.")
    return False


# ------------------------------------------------------------------
# State machine
# ------------------------------------------------------------------

def run(tx: SerialTransmitter) -> None:
    calibrator = VisionCoordinateCalibrator()
    ik = InverseKinematicsSolver(l1=20.0, l2=15.0)
    detector = HailoWeedDetector(confidence_threshold=CONFIDENCE_THRESHOLD)
    drivetrain = TrackDrivetrainController(tx)

    _perform_handshake(tx)
    detector.start()
    log.info("All subsystems online. Entering SEARCH state.")

    state = RobotState.SEARCH
    tick = 1.0 / CONTROL_LOOP_HZ

    while True:
        # ---- SEARCH ------------------------------------------------
        if state == RobotState.SEARCH:
            drivetrain.drive_straight(target_speed_pwm=SEARCH_SPEED_PWM)

            detection = detector.latest_detection
            if detection is not None:
                cx, cy, conf = detection
                log.info(f"Weed flagged — centroid=({cx:.0f},{cy:.0f}px) conf={conf:.2f}")
                state = RobotState.THREAT_INTERCEPT

        # ---- THREAT INTERCEPT --------------------------------------
        elif state == RobotState.THREAT_INTERCEPT:
            # a. Emergency halt
            tx.send_drive(0, 0)
            log.info("Emergency halt issued (DRIVE:0,0).")

            detection = detector.latest_detection
            if detection is None:
                log.warning("Detection lost before intercept — returning to SEARCH.")
                state = RobotState.SEARCH
                time.sleep(tick)
                continue

            # b. Pixel → ground coordinates
            cx, cy, _ = detection
            phys_x, phys_y = calibrator.pixel_to_cm(cx, cy)
            log.info(f"Ground coords: ({phys_x:.2f}, {phys_y:.2f}) cm")

            # c. Inverse kinematics
            theta1, theta2 = ik.solve_planar_angles(phys_x, phys_y)

            if theta1 is None:
                log.warning(
                    f"IK out of workspace for ({phys_x:.2f}, {phys_y:.2f}) cm — "
                    "skipping arm sequence."
                )
                state = RobotState.SEARCH
                time.sleep(tick)
                continue

            # d. Send ARM packet
            tx.send_arm(theta1, theta2)
            log.info(f"ARM packet sent — θ1={theta1}° θ2={theta2}°")

            # e. Wait for Arduino to signal sequence complete
            log.info("Awaiting RETRACTING signal from Arduino…")
            deadline = time.monotonic() + RETRACTING_TIMEOUT_S
            acked = False
            while time.monotonic() < deadline:
                line = tx.readline()
                if line == "RETRACTING":
                    log.info("Arduino retracting arm — returning to SEARCH.")
                    acked = True
                    break
            if not acked:
                log.warning("RETRACTING timeout — forcing return to SEARCH.")

            state = RobotState.SEARCH

        time.sleep(tick)


# ------------------------------------------------------------------
# Entry point
# ------------------------------------------------------------------

def main() -> None:
    log.info("Weeding robot initialising…")
    detector = None
    try:
        with SerialTransmitter() as tx:
            run(tx)

    except KeyboardInterrupt:
        log.info("Operator interrupt — shutting down.")

    except serial.SerialException as exc:
        log.error(f"Serial fault: {exc}")
        _emergency_brake_fallback()

    except Exception as exc:
        log.error(f"Critical fault ({type(exc).__name__}): {exc}")
        _emergency_brake_fallback()
        raise


def _emergency_brake_fallback() -> None:
    """Best-effort emergency stop — fires even if the normal TX path is closed."""
    try:
        with serial.Serial('/dev/ttyUSB0', 115200, timeout=1) as port:
            port.write(b"DRIVE:0,0\n")
        log.info("Emergency drivetrain brake issued.")
    except Exception as inner:
        log.error(f"Emergency brake also failed: {inner}")


if __name__ == "__main__":
    main()
