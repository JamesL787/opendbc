"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR, DBC
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.honda.eps_angle import ANGLE_TIMEOUT, DRIVE, LOOP_START_TIMEOUT, MISMATCH_TIMEOUT, STANDBY, STATUS_TIMEOUT, \
                                                   angle_mode, get_max_angle
from opendbc.sunnypilot.car.interfaces import setup_interfaces

ANGLE_FW = b'39990+TRW+A020\x00\x00'
STATUS = {"LAYOUT": 1, "LOOP_RUNNING": 1, "ACTIVE_MODE": 1, "BUILD_ID": 0x16}


def get_car(fw=ANGLE_FW, enabled=True, candidate=CAR.HONDA_CLARITY):
  CarInterface = interfaces[candidate]
  car_fw = [CarParams.CarFw(ecu="eps", fwVersion=fw)]
  CP = CarInterface.get_params(candidate, gen_empty_fingerprint(), car_fw, False, False, False)
  CP.carFw = car_fw
  CP_SP = CarInterface.get_params_sp(CP, candidate, gen_empty_fingerprint(), car_fw, False, False, False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"HondaEpsAngleMode": "1" if enabled else "0"}])
  return CarInterface(CP, CP_SP)


class TestEpsAngle(unittest.TestCase):
  def setUp(self):
    self.CI = get_car()
    self.packer = CANPacker(DBC[CAR.HONDA_CLARITY][Bus.pt])
    self.t = 0
    self.step(lat_active=False)  # the parser adds most messages on first use

  def step(self, angle=0., speed=20., lat_active=True, desired=0., status=None, published=None, latched=1, driver_status=0,
           send_angle=True, send_status=True):
    self.t += 10_000_000
    msgs = [
      self.packer.make_can_msg("ENGINE_DATA", 0, {"XMISSION_SPEED": speed * 3.6}),
      self.packer.make_can_msg("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": speed * 3.6 for w in ("FL", "FR", "RL", "RR")}),
      self.packer.make_can_msg("STEER_STATUS", 0, {"STEER_STATUS": driver_status}),
    ]
    if send_angle:
      msgs.append(self.packer.make_can_msg("EPS_LINEAR_ANGLE", 0, {"LINEAR_ANGLE": angle, "REF_LATCHED": latched,
                                                                  "PUBLISHED_ANGLE": angle if published is None else published}))
    if send_status:
      msgs.append(self.packer.make_can_msg("EPS_ANGLE_STATUS", 0, STATUS | (status or {})))
    CS, _ = self.CI.update([(self.t, msgs)])

    CC = structs.CarControl()
    CC.latActive = lat_active and not CS.steerFaultTemporary
    CC.actuators.steeringAngleDeg = desired
    actuators, can_sends = self.CI.apply(CC.as_reader(), structs.CarControlSP(), self.t)
    return CS, actuators, next(msg for msg in can_sends if msg[0] == 0xE4)

  def test_detection(self):
    for fw, enabled, candidate, expected in (
      (ANGLE_FW, True, CAR.HONDA_CLARITY, True),
      (ANGLE_FW, False, CAR.HONDA_CLARITY, False),
      (b'39990-TRW-A020\x00\x00', True, CAR.HONDA_CLARITY, False),
      (b'39990-TRW,A020\x00\x00', True, CAR.HONDA_CLARITY, False),
      (b'39990,TRW,A020\x00\x00', True, CAR.HONDA_CLARITY, False),
      (b'39990+TBA+A030\x00\x00', True, CAR.HONDA_CIVIC, False),
    ):
      CI = get_car(fw, enabled, candidate)
      self.assertEqual(expected, angle_mode(CI.CP, CI.CP_SP), (fw, enabled))
      self.assertEqual(expected, CI.CP.steerControlType == CarParams.SteerControlType.angle)

  def test_disabled_matches_stock(self):
    stock, disabled = get_car(b'39990-TRW-A020\x00\x00'), get_car(enabled=False)
    self.assertEqual(stock.CP.lateralTuning.to_dict(), disabled.CP.lateralTuning.to_dict())
    self.assertEqual(stock.CP.steerRatio, disabled.CP.steerRatio)
    self.assertEqual(stock.CP_SP.safetyParam, disabled.CP_SP.safetyParam)

  def test_steering_control(self):
    for _ in range(300):
      CS, actuators, msg = self.step(angle=5., desired=10.)
    self.assertFalse(CS.steerFaultTemporary)
    self.assertAlmostEqual(CS.steeringAngleDeg, 5.)
    self.assertAlmostEqual(actuators.steeringAngleDeg, 10., places=3)
    self.assertEqual(actuators.torque, 0.)
    self.assertEqual(msg[1][:4], (-100).to_bytes(2, "big", signed=True) + bytes([DRIVE, 0]))

    _, actuators, msg = self.step(angle=5., desired=10., lat_active=False)
    self.assertAlmostEqual(actuators.steeringAngleDeg, 5.)
    self.assertEqual(msg[1][:4], bytes([0, 0, STANDBY, 0]))

  def test_faults(self):
    # the number of good frames before the fault
    for frames, kwargs in (
      (0, {"status": {"BUILD_ID": 0x14}}),
      (0, {"status": {"BUILD_ID": 0x17}}),
      (0, {"status": {"LAYOUT": 0}}),
      (0, {"status": {"ACTIVE_MODE": 0}}),
      (0, {"status": {"LOOP_FAULT": 1}}),
      (0, {"latched": 0}),
      (0, {"driver_status": 4}),
      (LOOP_START_TIMEOUT, {"status": {"LOOP_RUNNING": 0}}),
      (MISMATCH_TIMEOUT - 1, {"angle": 20., "published": -20.}),
      (ANGLE_TIMEOUT, {"send_angle": False}),
      (STATUS_TIMEOUT, {"send_status": False}),
    ):
      with self.subTest(**kwargs):
        self.setUp()
        for _ in range(20):
          CS, _, msg = self.step()
        self.assertFalse(CS.steerFaultTemporary)
        self.assertEqual(msg[1][2], DRIVE)
        for i in range(frames + 1):
          CS, _, msg = self.step(**kwargs)
          self.assertEqual(i == frames, CS.steerFaultTemporary, i)
        self.assertEqual(msg[1][2], STANDBY)

  def test_no_angle_firmware_messages(self):
    self.CI = get_car()
    for _ in range(100):
      CS, _, msg = self.step(send_angle=False, send_status=False)
      self.assertTrue(CS.steerFaultTemporary)
      self.assertEqual(msg[1][:4], bytes([0, 0, STANDBY, 0]))

  def test_waits_for_wheel_inside_limit(self):
    limit = get_max_angle(20.)
    for angle, byte_2 in ((limit + 1., STANDBY), (limit - 1., DRIVE)):
      for _ in range(200):
        _, _, msg = self.step(angle=angle)
      self.assertEqual(msg[1][2], byte_2)

  def test_safety_allows_all_frames(self):
    safety = libsafety_py.libsafety
    for speed in (0.5, 7., 15., 30., 40.):
      for wheel_rate in (-60., 0., 60.):
        with self.subTest(speed=speed, wheel_rate=wheel_rate):
          self.setUp()
          safety.set_current_safety_param_sp(self.CI.CP_SP.safetyParam)
          safety.set_safety_hooks(CarParams.SafetyModel.hondaNidec, self.CI.CP.safetyConfigs[0].safetyParam)
          safety.init_tests()
          safety.set_controls_allowed(True)
          safety_packer = CANPacker(DBC[CAR.HONDA_CLARITY][Bus.pt])
          wheel, history, driving = 0., [0.] * 3, 0
          for i in range(600):
            safety.set_timer(self.t // 1000 + 1_000_000)
            for name, values in (("ENGINE_DATA", {"XMISSION_SPEED": speed * 3.6}), ("EPS_LINEAR_ANGLE", {"LINEAR_ANGLE": wheel})):
              msg = safety_packer.make_can_msg(name, 0, values)
              safety.safety_rx_hook(libsafety_py.make_CANPacket(msg[0], msg[2], msg[1]))
            # openpilot sees the angle two frames late, disengages and ends up far past the limit on purpose
            history = [wheel] + history[:2]
            lat_active = i > 20 and not 300 < i < 320
            _, actuators, msg = self.step(angle=history[2], speed=speed, lat_active=lat_active, desired=1000. if i < 450 else -1000.)
            self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(msg[0], msg[2], msg[1])), i)
            driving += msg[1][2] == DRIVE
            # the driver turns the wheel, then it follows openpilot or returns to center
            if i < 40:
              wheel += wheel_rate * 0.01
            elif msg[1][2] == DRIVE:
              wheel += 0.2 * (actuators.steeringAngleDeg - wheel)
            else:
              wheel *= 0.98
          self.assertGreater(driving, 400)
    safety.set_current_safety_param_sp(0)


if __name__ == "__main__":
  unittest.main()
