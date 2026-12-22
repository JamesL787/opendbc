import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR
from opendbc.sunnypilot.car.honda import pcm_acc


def params(candidate, pedal=True):
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x184] = 8  # what marks a Honda as a hybrid
  if pedal:
    fingerprint[0][0x201] = 6
  CarInterface = interfaces[candidate]
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  return CarInterface, CP, CP_SP


class TestClarityPcmAcc(unittest.TestCase):
  def test_only_the_clarity_with_an_interceptor_qualifies(self):
    self.assertTrue(pcm_acc.qualified(*params(CAR.HONDA_CLARITY)[1:]))
    self.assertFalse(pcm_acc.qualified(*params(CAR.HONDA_CLARITY, pedal=False)[1:]))
    self.assertFalse(pcm_acc.qualified(*params(CAR.HONDA_CIVIC)[1:]))

  def test_hud_gas_follows_stock_braking_values(self):
    self.assertEqual(pcm_acc.hud_gas(0.0), 38)
    values = [pcm_acc.hud_gas(float(v)) for v in range(40)]
    self.assertEqual(values, sorted(values))
    self.assertEqual(max(values), 98)


if __name__ == "__main__":
  unittest.main()
