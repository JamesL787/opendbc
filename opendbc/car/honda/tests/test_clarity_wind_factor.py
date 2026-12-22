import unittest
from unittest.mock import patch

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR


class TestClarityWindFactor(unittest.TestCase):
  @staticmethod
  def _controller(candidate):
    CarInterface = interfaces[candidate]
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x201] = 6
    CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
    with patch("opendbc.car.honda.carcontroller.Params") as params:
      params.return_value.get.return_value = 4.5
      return CarInterface(CP, CP_SP).CC

  def test_only_the_clarity_ignores_the_learned_value(self):
    clarity = self._controller(CAR.HONDA_CLARITY)
    self.assertEqual((clarity.windfactor, clarity.windfactor_before_brake), (1.0, 1.0))
    self.assertFalse(clarity.learn_windfactor)
    civic = self._controller(CAR.HONDA_CIVIC)
    self.assertEqual(civic.windfactor, 4.5)
    self.assertTrue(civic.learn_windfactor)


if __name__ == "__main__":
  unittest.main()
