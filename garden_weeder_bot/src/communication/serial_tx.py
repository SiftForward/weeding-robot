import serial
import time
from typing import Optional


class SerialTransmitter:
    """
    Manages the USB-C serial link between the Raspberry Pi and Arduino Nano ESP32.
    Packets are UTF-8 newline-terminated strings, e.g. "ARM:45.0,30.0\n".
    """

    def __init__(self, port: str = '/dev/ttyUSB0', baud: int = 115200, timeout: float = 1.0):
        self._port = port
        self._baud = baud
        self._timeout = timeout
        self._ser: Optional[serial.Serial] = None

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> None:
        self._ser = serial.Serial(self._port, self._baud, timeout=self._timeout)
        time.sleep(2)  # wait for Arduino bootloader to finish

    def disconnect(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.disconnect()

    # ------------------------------------------------------------------
    # Packet senders
    # ------------------------------------------------------------------

    def send_arm(self, theta1: float, theta2: float) -> None:
        """Send joint angles to the arm controller."""
        self._write(f"ARM:{theta1},{theta2}\n")

    def send_drive(self, left_pwm: int, right_pwm: int) -> None:
        """Send drivetrain PWM values (0–255)."""
        self._write(f"DRIVE:{left_pwm},{right_pwm}\n")

    def send_pump(self, state: bool) -> None:
        """Activate (True) or deactivate (False) the spray pump."""
        self._write(f"PUMP:{'ON' if state else 'OFF'}\n")

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def readline(self) -> str:
        """Read one newline-terminated response from the Arduino. Returns '' on timeout."""
        if self._ser is None or not self._ser.is_open:
            raise RuntimeError("Serial port is not open — call connect() first.")
        return self._ser.readline().decode('utf-8', errors='ignore').strip()

    def _write(self, packet: str) -> None:
        if self._ser is None or not self._ser.is_open:
            raise RuntimeError("Serial port is not open — call connect() first.")
        self._ser.write(packet.encode('utf-8'))
