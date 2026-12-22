import unittest

from opendbc.sunnypilot.car.honda.clarity_brake import BRAKE_MAX, clarity_brake_command


class TestClarityBrake(unittest.TestCase):
  def test_curve(self):
    self.assertEqual(clarity_brake_command(0.0, 10.0), 0)
    self.assertEqual(clarity_brake_command(1.0, 10.0), BRAKE_MAX)
    self.assertEqual(BRAKE_MAX, 320)
    self.assertIn(clarity_brake_command(1.7 / 4.8, 10.0), (111, 112))
    commands = [clarity_brake_command(f / 100, 10.0) for f in range(101)]
    self.assertEqual(commands, sorted(commands))

  def test_linear_floor_only_at_low_speed(self):
    self.assertEqual(clarity_brake_command(0.1, 0.0), int(0.1 * 256))
    self.assertLess(clarity_brake_command(0.1, 10.0), int(0.1 * 256))
