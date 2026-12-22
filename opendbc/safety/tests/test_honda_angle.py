#!/usr/bin/env python3
"""The Clarity's angle-capable EPS firmware: honda.h honda_clarity_angle_checks. The Honda bases are used through their module
so their tests are not collected again here."""
import unittest

import numpy as np

import opendbc.safety.tests.common as common
from opendbc.car.structs import CarParams
from opendbc.safety.tests import test_honda
from opendbc.sunnypilot.car.honda.clarity_angle.protocol import DRIVE, STANDBY
from opendbc.sunnypilot.car.honda.clarity_angle.sender import AngleSender, max_angle
from opendbc.sunnypilot.car.honda.values_ext import HondaSafetyFlagsSP

MAX_RT_MSGS = int(100 * common.RT_INTERVAL / 1e6 * 1.2 + 1)  # rt_max_msgs at 100 Hz


class HondaClarityAngleBase(test_honda.TestHondaNidecSafetyBase):
  BRAKE_SIG = "COMPUTER_BRAKE_HYBRID"
  DBC = "honda_clarity_hybrid_2018_can_generated"
  MAX_BRAKE = 320
  SP = HondaSafetyFlagsSP.NIDEC_HYBRID | HondaSafetyFlagsSP.CLARITY_BRAKE | HondaSafetyFlagsSP.CLARITY_ANGLE

  SPEEDS = (0., 1.5, 3., 5., 6., 8., 10., 12., 16., 20., 25., 30., 40.)  # m/s

  def setUp(self):
    self._safety_param_sp = self.SP
    test_honda.TestHondaNidecSafetyBase.setUp(self)

  # *** messages, angles in raw CAN units ***
  def _angle_msg(self, target, byte2=DRIVE, byte3=0):
    values = {"STEER_TORQUE": target, "STEER_TORQUE_REQUEST": byte2 >> 7, "SET_ME_X00": byte2 & 0x7F, "SET_ME_X00_2": byte3}
    return self.packer.make_can_msg_safety("STEERING_CONTROL", 0, values)

  def _lateral_steer_msg(self):
    self._measure(0)
    return self._angle_msg(0)

  def _angle_meas_msg(self, raw, bad_checksum=False):
    msg = self.packer.make_can_msg_safety("EPS_LINEAR_ANGLE", 0, {"LINEAR_ANGLE": -raw / 10.})
    if bad_checksum:
      msg[0].data[7] ^= 1
    return msg

  def _steer_status_msg(self, status):
    return self.packer.make_can_msg_safety("STEER_STATUS", 0, {"STEER_STATUS": status})

  # *** state ***
  def _measure(self, raw):
    for _ in range(common.MAX_SAMPLE_VALS):
      self._rx(self._angle_meas_msg(raw))

  def _drive_at(self, speed):
    for _ in range(common.MAX_SAMPLE_VALS):
      self._rx(self._speed_msg(speed * 3.6))

  def _start(self, raw=0, speed=10., allowed=True):
    """not steering, with the wheel at raw"""
    self.now = 1_000_000
    self.safety.set_timer(self.now)
    self._drive_at(speed)
    self._measure(raw)
    self.safety.set_controls_allowed(allowed)
    self.assertTrue(self._tx(self._angle_msg(0, STANDBY)))

  def _tick(self):
    self.now += 10_000
    self.safety.set_timer(self.now)

  # *** limits ***
  @staticmethod
  def _max_angle(speed):
    return min(int(max_angle(speed - 1.) * 10 + 1), 5784)

  @staticmethod
  def _max_step(speed):
    speed = max(speed - 1., 1.)
    jump = np.interp(speed, [0., 5., 8., 10., 12., 15., 20., 25., 30.], [4., 4., 3.1, 2.5, 1.9, 1., 1., 1., 1.])  # the EPS's own table
    return int(min(max_angle(speed) / 100., jump) * 10 + 1)

  # *** tests ***
  def test_steer_safety_check(self):
    # replaces the torque test: a torque word never passes, with controls or without
    for controls_allowed in (False, True):
      self._start(allowed=controls_allowed)
      self.assertTrue(self._tx(self._send_steer_msg(0)))
      self.assertFalse(self._tx(self._send_steer_msg(1)))
      self.assertFalse(self._tx(self._send_steer_msg(0x1000)))

  def test_frame_format(self):
    allowed_without_target = {0x00, STANDBY}
    for controls_allowed in (False, True):
      for byte2 in range(256):
        self._start(allowed=controls_allowed)
        should_tx = byte2 in allowed_without_target or (byte2 == DRIVE and controls_allowed)
        self.assertEqual(should_tx, self._tx(self._angle_msg(0, byte2)), (controls_allowed, hex(byte2)))
        self._start(allowed=controls_allowed)
        self.assertEqual(byte2 == DRIVE and controls_allowed, self._tx(self._angle_msg(1, byte2)), (controls_allowed, hex(byte2)))
        for byte3 in (1, 0x80):
          self._start(allowed=controls_allowed)
          self.assertFalse(self._tx(self._angle_msg(0, byte2, byte3)))

  def test_mads_allows_lateral(self):
    self._start(allowed=False)
    self.assertFalse(self._tx(self._angle_msg(0)))
    self.safety.set_mads_params(True, False, False)
    self.safety.set_controls_allowed_lateral(True)
    self.assertTrue(self._tx(self._angle_msg(0)))
    self.assertFalse(self._tx(self._angle_msg(self._max_step(10.) + 1)))
    self.safety.set_controls_allowed_lateral(False)
    self.assertFalse(self._tx(self._angle_msg(0)))

  def test_limit_numbers(self):
    for speed, limit in ((2., 5784), (6., 3980), (11., 1031), (21., 294), (31., 158)):
      self.assertEqual(limit, self._max_angle(speed), speed)
    for speed, step in ((3., 41), (6., 40), (11., 11), (21., 3)):
      self.assertEqual(step, self._max_step(speed), speed)

  def test_first_target_near_the_wheel(self):
    for speed in self.SPEEDS:
      step = self._max_step(speed)
      for sign in (-1, 1):
        for raw in (0, sign * (self._max_angle(speed) - step)):
          for target, should_tx in ((raw, True), (raw + sign * step, True), (raw + sign * (step + 1), False), (raw - sign * (step + 1), False)):
            self._start(raw, speed)
            self.assertEqual(should_tx, self._tx(self._angle_msg(target)), (speed, raw, target))

  def test_first_target_any_recent_sample(self):
    # openpilot's angle is one or two samples older than panda's
    step = self._max_step(20.)
    for target, should_tx in ((-step - 1, False), (-step, True), (75, True), (150 + step, True), (150 + step + 1, False)):
      self._start(0, 20.)
      for raw in (0, 30, 60, 90, 120, 150):
        self._rx(self._angle_meas_msg(raw))
      self.assertEqual(should_tx, self._tx(self._angle_msg(target)), target)

  def test_step_from_last_target(self):
    for speed in self.SPEEDS:
      step = self._max_step(speed)
      for sign in (-1, 1):
        self._start(0, speed)
        self.assertTrue(self._tx(self._angle_msg(sign * step)))
        self.assertTrue(self._tx(self._angle_msg(sign * 2 * step)))
        self.assertFalse(self._tx(self._angle_msg(sign * (3 * step + 1))))
        # blocked: the next target starts from the wheel again
        self.assertFalse(self._tx(self._angle_msg(sign * 3 * step)))
        self.assertTrue(self._tx(self._angle_msg(sign * step)))
        # so does the first one after STANDBY
        self.assertTrue(self._tx(self._angle_msg(sign * 2 * step)))
        self.assertTrue(self._tx(self._angle_msg(0, STANDBY)))
        self.assertFalse(self._tx(self._angle_msg(sign * 2 * step)))

  def test_lateral_accel_limit(self):
    for speed in self.SPEEDS:
      limit = self._max_angle(speed)
      for sign in (-1, 1):
        self._start(sign * limit, speed)
        self.assertTrue(self._tx(self._angle_msg(sign * limit)))
        self.assertFalse(self._tx(self._angle_msg(sign * (limit + 1))), speed)
        # no exception for a wheel that is already beyond it
        self._start(sign * (limit + 5), speed)
        self.assertFalse(self._tx(self._angle_msg(sign * (limit + 5))), speed)

  def test_limit_shrinks_with_speed(self):
    limit = self._max_angle(10.)
    self._start(limit, 10.)
    self.assertTrue(self._tx(self._angle_msg(limit)))
    self._drive_at(20.)
    self.assertFalse(self._tx(self._angle_msg(limit)))

  def test_rt_limits(self):
    self._start()
    for i in range(MAX_RT_MSGS * 2):
      self.assertEqual(i <= MAX_RT_MSGS, self._tx(self._angle_msg(0)), i)
    # the window starts over with time ...
    self.safety.set_timer(self.now + common.RT_INTERVAL)
    self._measure(0)
    self.assertFalse(self._tx(self._angle_msg(0)))
    self.assertTrue(self._tx(self._angle_msg(0)))
    # ... with STANDBY, and without lateral control
    for controls_allowed, byte2 in ((True, STANDBY), (False, DRIVE)):
      self._start()
      for _ in range(MAX_RT_MSGS):
        self.assertTrue(self._tx(self._angle_msg(0)))
      self.safety.set_controls_allowed(controls_allowed)
      self._tx(self._angle_msg(0, byte2))
      self.safety.set_controls_allowed(True)
      for _ in range(MAX_RT_MSGS):
        self.assertTrue(self._tx(self._angle_msg(0)))

  def test_measured_angle_required(self):
    self.safety.set_timer(10_000)
    self._drive_at(10.)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._angle_msg(0)))
    self._rx(self._angle_meas_msg(100))
    self.assertFalse(self._tx(self._angle_msg(0)))  # the first sample fills the window
    self.assertTrue(self._tx(self._angle_msg(100)))

  def test_measured_angle_timeout(self):
    for elapsed, should_tx in ((50_000, True), (50_001, False)):
      self._start(100)
      self.safety.set_timer(self.now + elapsed)
      # neither the published angle nor a corrupt frame counts
      self._rx(self.packer.make_can_msg_safety("STEERING_SENSORS", 0, {"STEER_ANGLE": -10.}))
      self.assertFalse(self._rx(self._angle_meas_msg(100, bad_checksum=True)))
      self.safety.set_controls_allowed(True)
      self.assertEqual(should_tx, self._tx(self._angle_msg(100)))

  def test_hard_press_blocks_targets(self):
    for status in range(8):
      self._start()
      self._rx(self._steer_status_msg(status))
      self.assertEqual(status != 4, self._tx(self._angle_msg(0)), status)
      self.assertTrue(self._tx(self._angle_msg(0, STANDBY)))
      self._rx(self._steer_status_msg(0))
      self.assertTrue(self._tx(self._angle_msg(0)))

  def test_steering_angle_measurements(self):
    self._common_measurement_test(lambda deg: self._angle_meas_msg(deg * 10), -500, 500, 10, self.safety.get_angle_meas_min, self.safety.get_angle_meas_max)

  def test_bosch_does_not_inherit_the_angle_rule(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hondaBosch, 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(common.make_msg(0, 0xE4, dat=b"\x10\x00\x80\x00\x00")))

  # *** openpilot's sender against panda ***
  def _run_sender(self, sender, desired, wheel, speed, steer=True, rate=0., lag_wheel=None):
    """one 10 ms frame, every message must pass. Returns the raw target or None"""
    self._tick()
    self._rx(self._angle_meas_msg(round(wheel * -10)))
    target = sender.update(steer, desired, wheel if lag_wheel is None else lag_wheel, rate, speed)
    msg = self._angle_msg(0, STANDBY) if target is None else self._angle_msg(target)
    self.assertTrue(self._tx(msg), (speed, desired, wheel, target))
    return target

  def test_sender_reaches_its_limit(self):
    for speed in (1.5, 3., 10., 15., 20., 30., 40.):
      for sign in (-1, 1):
        self._start(0, speed)
        sender, wheel = AngleSender(), 0.
        for _ in range(800):
          target = self._run_sender(sender, sign * 1000., wheel, speed)
          wheel = target / -10.
        self.assertAlmostEqual(wheel, sign * max_angle(speed), delta=0.06)

  def test_sender_through_an_override(self):
    # the driver turns the wheel away at 350 deg/s and lets go: the target stays the plan
    for speed in (2.2, 10., 20.):
      self._start(0, speed)
      plan = 0.5 * max_angle(speed)
      sender, wheel = AngleSender(), 0.
      for i in range(1000):
        if 200 <= i < 400:
          wheel = max(wheel - 3.5, -450.)
        else:
          wheel += 0.2 * (sender.angle - wheel)
        target = self._run_sender(sender, plan, wheel, speed)
        self.assertIsNotNone(target)
      self.assertAlmostEqual(target / -10., plan, delta=0.06)

  def test_sender_engages_on_a_moving_wheel(self):
    for speed in (10., 20., 30.):
      for rate in (-60., -20., 20., 60.):
        for lag in (1, 2):
          self._start(0, speed)
          sender, wheels = AngleSender(), [0.] * 3
          for i in range(150):
            wheels.append(wheels[-1] + rate * 0.01 if i < 30 else sender.angle)
            self._run_sender(sender, 0., wheels[-1], speed, steer=i >= 5, rate=rate if i < 30 else 0., lag_wheel=wheels[-1 - lag])

  def test_sender_waits_for_a_wheel_beyond_the_limit(self):
    for speed in (7., 8., 12., 20.):
      limit = max_angle(speed)
      wheel = 1.3 * limit
      self._start(round(wheel * -10), speed)
      sender, engaged = AngleSender(), False
      for _ in range(600):
        wheel = max(wheel - 0.5, 0.5 * limit)
        engaged |= self._run_sender(sender, 0.5 * limit, wheel, speed, rate=-50.) is not None
        self.assertTrue(engaged or wheel > limit)
      self.assertTrue(engaged)


class TestHondaNidecClarityAngleSafety(HondaClarityAngleBase, test_honda.TestHondaNidecPcmSafety):
  """The Clarity in angle mode"""


class TestHondaNidecClarityAngleGasInterceptorSafety(HondaClarityAngleBase, test_honda.TestHondaNidecGasInterceptorSafety):
  """The Clarity in angle mode with a gas interceptor"""
  SP = HondaClarityAngleBase.SP | HondaSafetyFlagsSP.GAS_INTERCEPTOR


class TestHondaNidecClarityTorqueSafety(test_honda.TestHondaNidecClarityBrakeSafety):
  """The Clarity steered by torque: the same as before, except that no frame its EPS could take for an angle passes"""

  def test_angle_frames_blocked(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for byte2 in range(256):
        values = {"STEER_TORQUE_REQUEST": byte2 >> 7, "SET_ME_X00": byte2 & 0x7F}
        self.assertEqual((byte2 & 0x0C) != 0x0C, self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", 0, values)))

  def test_other_hondas_unchanged(self):
    for safety_param_sp in (0, HondaSafetyFlagsSP.NIDEC_HYBRID):
      self.safety.set_current_safety_param_sp(safety_param_sp)
      self.safety.set_safety_hooks(CarParams.SafetyModel.hondaNidec, 0)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      for byte2 in range(256):
        values = {"STEER_TORQUE_REQUEST": byte2 >> 7, "SET_ME_X00": byte2 & 0x7F}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("STEERING_CONTROL", 0, values)))


if __name__ == "__main__":
  unittest.main()
