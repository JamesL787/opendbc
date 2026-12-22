import unittest

from opendbc.car.honda import carcontroller


class TestNidecBrakeBoost(unittest.TestCase):
  def setUp(self):
    carcontroller._BrakeModifier = 0.0

  def test_long_hard_stop_keeps_full_brake(self):
    brakes = [carcontroller.compute_gb_honda_nidec(-4.0, 20.0)[1] for _ in range(1500)]  # 15 s
    self.assertEqual(brakes, sorted(brakes))
    self.assertEqual(brakes[-1], 1.0)

  def test_boost_resets_when_the_request_eases(self):
    for _ in range(1500):
      carcontroller.compute_gb_honda_nidec(-4.0, 20.0)
    self.assertAlmostEqual(carcontroller.compute_gb_honda_nidec(-2.4, 20.0)[1], 0.5)


if __name__ == "__main__":
  unittest.main()
