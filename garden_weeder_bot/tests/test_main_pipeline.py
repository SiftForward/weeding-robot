"""
tests/test_main_pipeline.py

Mock pipeline tests.  Feeds fake weed pixel coordinates through the full
processing chain and verifies:

  1. Drivetrain halt (DRIVE:0,0) is the first serial write.
  2. IK math produces correct joint angles for an in-range target.
  3. ARM packet string is correctly formatted and sent.
  4. Out-of-workspace detections produce no ARM packet.
  5. Pipeline handles sequential detections without crashing.

No physical hardware required — serial.Serial is mocked throughout.

Test pixel  : (200, 100)  →  x_cm = 200*0.12 + 5.0 = 29.0
                               y_cm = 100*0.12       = 12.0
Workspace   : reach = sqrt(29²+12²) ≈ 31.4 cm  <  L1+L2 = 35 cm  ✓
Expected IK : theta1 = 0.0°,  theta2 = 53.13°
"""

import sys
import unittest
from unittest.mock import MagicMock, call, patch

sys.path.insert(0, '.')

import src.main as main_module
from src.communication.serial_tx import SerialTransmitter
from src.drivetrain.controller import TrackDrivetrainController
from src.kinematics.ik_solver import InverseKinematicsSolver
from src.main import _perform_handshake
from src.vision.calibrator import VisionCoordinateCalibrator, PixelCalibrator
from src.vision.detector import HailoWeedDetector

# ---------------------------------------------------------------------------
# Shared test fixture values
# ---------------------------------------------------------------------------

FAKE_PIXEL_X   = 200.0   # maps to 29.0 cm — inside arm workspace
FAKE_PIXEL_Y   = 100.0   # maps to 12.0 cm
FAKE_CONF      = 0.92
OOB_PIXEL_X    = 999.0   # maps to ~124 cm — outside arm workspace
OOB_PIXEL_Y    = 999.0


def _mock_tx(readline_value: bytes = b'READY\n') -> tuple:
    """Return (SerialTransmitter, mock_port) with a patched serial connection."""
    port = MagicMock()
    port.is_open = True
    port.readline.return_value = readline_value
    with patch('serial.Serial', return_value=port):
        tx = SerialTransmitter()
        tx.connect()
    return tx, port


# ---------------------------------------------------------------------------
# 1. Calibration
# ---------------------------------------------------------------------------

class TestCalibration(unittest.TestCase):
    """VisionCoordinateCalibrator: pixel → centimetre mapping."""

    def setUp(self):
        self.cal = VisionCoordinateCalibrator(px_to_cm=0.12, offset_x_cm=5.0)

    def test_known_pixel_maps_to_correct_cm(self):
        x, y = self.cal.pixel_to_cm(FAKE_PIXEL_X, FAKE_PIXEL_Y)
        self.assertAlmostEqual(x, 29.0, places=2)
        self.assertAlmostEqual(y, 12.0, places=2)

    def test_origin_pixel_returns_x_offset_only(self):
        x, y = self.cal.pixel_to_cm(0.0, 0.0)
        self.assertAlmostEqual(x, 5.0, places=2)
        self.assertAlmostEqual(y, 0.0, places=2)

    def test_pixelcalibrator_alias_is_same_class(self):
        self.assertIs(PixelCalibrator, VisionCoordinateCalibrator)


# ---------------------------------------------------------------------------
# 2. Inverse kinematics
# ---------------------------------------------------------------------------

class TestInverseKinematics(unittest.TestCase):
    """InverseKinematicsSolver: angle computation and boundary enforcement."""

    def setUp(self):
        self.ik = InverseKinematicsSolver(l1=20.0, l2=15.0)

    def test_in_range_target_returns_valid_angles(self):
        t1, t2 = self.ik.solve_planar_angles(29.0, 12.0)
        self.assertIsNotNone(t1)
        self.assertIsNotNone(t2)

    def test_known_point_produces_correct_angles(self):
        # cos(theta2) = (29²+12²-20²-15²)/(2·20·15) = 360/600 = 0.6
        # theta2 = acos(0.6) ≈ 53.13°
        # k1=29, k2=12 → theta1 = atan2(12,29)-atan2(12,29) = 0°
        t1, t2 = self.ik.solve_planar_angles(29.0, 12.0)
        self.assertAlmostEqual(t1, 0.0,   places=1)
        self.assertAlmostEqual(t2, 53.13, places=1)

    def test_target_beyond_max_reach_returns_none(self):
        t1, t2 = self.ik.solve_planar_angles(80.0, 0.0)   # 80 cm > 35 cm reach
        self.assertIsNone(t1)
        self.assertIsNone(t2)

    def test_target_inside_dead_zone_returns_none(self):
        t1, t2 = self.ik.solve_planar_angles(0.1, 0.0)    # 0.1 cm < 5 cm min reach
        self.assertIsNone(t1)
        self.assertIsNone(t2)

    def test_theta2_is_always_non_negative(self):
        # acos always returns [0, π], so theta2 ∈ [0°, 180°]
        t1, t2 = self.ik.solve_planar_angles(29.0, 12.0)
        self.assertGreaterEqual(t2, 0.0)


# ---------------------------------------------------------------------------
# 3. Serial packet format
# ---------------------------------------------------------------------------

class TestSerialPackets(unittest.TestCase):
    """SerialTransmitter: verify packet string encoding."""

    def setUp(self):
        self.tx, self.port = _mock_tx()

    def test_arm_packet_format(self):
        self.tx.send_arm(0.0, 53.13)
        self.port.write.assert_called_once_with(b'ARM:0.0,53.13\n')

    def test_emergency_halt_packet_format(self):
        self.tx.send_drive(0, 0)
        self.port.write.assert_called_once_with(b'DRIVE:0,0\n')

    def test_search_speed_packet_format(self):
        self.tx.send_drive(90, 90)
        self.port.write.assert_called_once_with(b'DRIVE:90,90\n')

    def test_readline_strips_and_decodes(self):
        self.port.readline.return_value = b'RETRACTING\n'
        self.assertEqual(self.tx.readline(), 'RETRACTING')

    def test_readline_handles_empty_response(self):
        self.port.readline.return_value = b''
        self.assertEqual(self.tx.readline(), '')


# ---------------------------------------------------------------------------
# 4. Drivetrain controller
# ---------------------------------------------------------------------------

class TestDrivetrain(unittest.TestCase):
    """TrackDrivetrainController: PWM clamping, caching, and halt."""

    def setUp(self):
        self.tx, self.port = _mock_tx()
        self.drive = TrackDrivetrainController(self.tx)

    def test_drive_straight_sends_symmetric_pwm(self):
        self.drive.drive_straight(target_speed_pwm=90)
        self.port.write.assert_called_once_with(b'DRIVE:90,90\n')

    def test_drive_straight_clamps_above_255(self):
        self.drive.drive_straight(target_speed_pwm=999)
        self.port.write.assert_called_once_with(b'DRIVE:255,255\n')

    def test_drive_straight_clamps_below_zero(self):
        # Establish a non-zero baseline so the clamped value triggers a write
        self.drive.drive_straight(target_speed_pwm=50)
        self.port.reset_mock()
        self.drive.drive_straight(target_speed_pwm=-10)
        self.port.write.assert_called_once_with(b'DRIVE:0,0\n')

    def test_halt_sends_zero_pwm(self):
        self.drive.halt()
        self.port.write.assert_called_once_with(b'DRIVE:0,0\n')

    def test_duplicate_speed_command_not_resent(self):
        self.drive.drive_straight(target_speed_pwm=90)
        self.drive.drive_straight(target_speed_pwm=90)
        self.assertEqual(self.port.write.call_count, 1)

    def test_speed_change_is_resent(self):
        self.drive.drive_straight(target_speed_pwm=90)
        self.drive.drive_straight(target_speed_pwm=120)
        self.assertEqual(self.port.write.call_count, 2)


# ---------------------------------------------------------------------------
# 5. Full pipeline integration
# ---------------------------------------------------------------------------

class TestFullPipeline(unittest.TestCase):
    """
    End-to-end: fake pixel coords → halt → IK → ARM packet.

    Exercises the exact THREAT_INTERCEPT sequence that main.run() performs
    without engaging the infinite control loop.
    """

    def setUp(self):
        self.tx, self.port = _mock_tx()
        self.cal   = VisionCoordinateCalibrator(px_to_cm=0.12, offset_x_cm=5.0)
        self.ik    = InverseKinematicsSolver(l1=20.0, l2=15.0)
        self.drive = TrackDrivetrainController(self.tx)

    def _intercept(self, px: float, py: float) -> tuple:
        """Mirrors the THREAT_INTERCEPT state in main.run()."""
        self.tx.send_drive(0, 0)                              # a. halt
        phys_x, phys_y = self.cal.pixel_to_cm(px, py)        # b. calibrate
        t1, t2 = self.ik.solve_planar_angles(phys_x, phys_y) # c. IK
        if t1 is not None:
            self.tx.send_arm(t1, t2)                          # d. send ARM
        return t1, t2, phys_x, phys_y

    # --- ordering -----------------------------------------------------------

    def test_halt_is_first_serial_write(self):
        self._intercept(FAKE_PIXEL_X, FAKE_PIXEL_Y)
        first_call = self.port.write.call_args_list[0]
        self.assertEqual(first_call, call(b'DRIVE:0,0\n'))

    def test_arm_packet_follows_halt(self):
        self._intercept(FAKE_PIXEL_X, FAKE_PIXEL_Y)
        writes = self.port.write.call_args_list
        self.assertGreaterEqual(len(writes), 2)
        self.assertEqual(writes[0], call(b'DRIVE:0,0\n'))
        self.assertIn(b'ARM:', writes[1].args[0])

    # --- correctness --------------------------------------------------------

    def test_arm_packet_encodes_ik_angles(self):
        t1, t2, _, _ = self._intercept(FAKE_PIXEL_X, FAKE_PIXEL_Y)
        expected = f'ARM:{t1},{t2}\n'.encode()
        self.port.write.assert_called_with(expected)

    def test_pixel_to_cm_mapping_is_correct(self):
        _, _, phys_x, phys_y = self._intercept(FAKE_PIXEL_X, FAKE_PIXEL_Y)
        self.assertAlmostEqual(phys_x, 29.0, places=2)
        self.assertAlmostEqual(phys_y, 12.0, places=2)

    # --- boundary -----------------------------------------------------------

    def test_out_of_workspace_pixel_sends_no_arm_packet(self):
        self._intercept(OOB_PIXEL_X, OOB_PIXEL_Y)
        arm_writes = [
            c for c in self.port.write.call_args_list
            if b'ARM:' in c.args[0]
        ]
        self.assertEqual(len(arm_writes), 0)

    def test_out_of_workspace_still_halts(self):
        self._intercept(OOB_PIXEL_X, OOB_PIXEL_Y)
        self.assertIn(call(b'DRIVE:0,0\n'), self.port.write.call_args_list)

    # --- stability ----------------------------------------------------------

    def test_sequential_detections_do_not_crash(self):
        coords = [(200.0, 100.0), (180.0, 90.0), (210.0, 110.0)]
        for px, py in coords:
            self.port.reset_mock()
            self._intercept(px, py)
            self.assertIn(call(b'DRIVE:0,0\n'), self.port.write.call_args_list)

    def test_only_one_arm_packet_per_detection(self):
        self._intercept(FAKE_PIXEL_X, FAKE_PIXEL_Y)
        arm_writes = [
            c for c in self.port.write.call_args_list
            if b'ARM:' in c.args[0]
        ]
        self.assertEqual(len(arm_writes), 1)


# ---------------------------------------------------------------------------
# 6. Handshake
# ---------------------------------------------------------------------------

class TestHandshake(unittest.TestCase):
    """_perform_handshake: READY acknowledgement and graceful timeout."""

    def test_returns_true_on_ready(self):
        tx, _ = _mock_tx(readline_value=b'READY\n')
        self.assertTrue(_perform_handshake(tx))

    def test_returns_false_on_timeout(self):
        tx, _ = _mock_tx(readline_value=b'')   # simulate silence
        with patch.object(main_module, 'HANDSHAKE_TIMEOUT_S', 0.05):
            result = _perform_handshake(tx)
        self.assertFalse(result)

    def test_ping_packet_sent_before_listening(self):
        tx, port = _mock_tx(readline_value=b'READY\n')
        _perform_handshake(tx)
        self.assertEqual(port.write.call_args_list[0], call(b'PING\n'))


# ---------------------------------------------------------------------------

if __name__ == '__main__':
    unittest.main(verbosity=2)
