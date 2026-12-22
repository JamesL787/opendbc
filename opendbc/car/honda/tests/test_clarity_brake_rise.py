import unittest

from opendbc.car import DT_CTRL, gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR


class TestClarityBrakeRise(unittest.TestCase):
  @staticmethod
  def _rise_rate(candidate):
    CarInterface = interfaces[candidate]
    fingerprint = gen_empty_fingerprint()
    CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
    return CarInterface(CP, CP_SP).CC.brake_rise_rate

  def test_only_the_clarity_builds_slower(self):
    self.assertAlmostEqual(self._rise_rate(CAR.HONDA_CLARITY), DT_CTRL)
    self.assertAlmostEqual(self._rise_rate(CAR.HONDA_CIVIC), 3 * DT_CTRL)


if __name__ == "__main__":
  unittest.main()
