import logging
from src.communication.serial_tx import SerialTransmitter

log = logging.getLogger(__name__)


class TrackDrivetrainController:
    """
    High-level controller for the dual-track IBT-2 drivetrain.
    Translates movement intents into DRIVE serial packets.

    PWM range accepted by the Arduino: 0–255.
    """

    def __init__(self, serial_tx: SerialTransmitter):
        self._tx = serial_tx
        self._left_pwm = 0
        self._right_pwm = 0

    def drive_straight(self, target_speed_pwm: int = 90) -> None:
        """Command both tracks to the same forward PWM value."""
        pwm = max(0, min(255, target_speed_pwm))
        if self._left_pwm != pwm or self._right_pwm != pwm:
            self._tx.send_drive(pwm, pwm)
            self._left_pwm = self._right_pwm = pwm
            log.debug(f"Drivetrain: straight @ PWM {pwm}")

    def halt(self) -> None:
        """Immediately zero both tracks."""
        self._tx.send_drive(0, 0)
        self._left_pwm = self._right_pwm = 0
        log.debug("Drivetrain: halted")

    def turn(self, left_pwm: int, right_pwm: int) -> None:
        """Differential turn — supply different PWM values per track."""
        l = max(0, min(255, left_pwm))
        r = max(0, min(255, right_pwm))
        self._tx.send_drive(l, r)
        self._left_pwm, self._right_pwm = l, r
        log.debug(f"Drivetrain: turn L={l} R={r}")
