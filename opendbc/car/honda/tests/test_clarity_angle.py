import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR, DBC
from opendbc.sunnypilot.car.honda.clarity_angle import status
from opendbc.sunnypilot.car.honda.clarity_angle.mode import ANGLE_MODE_PARAM
from opendbc.sunnypilot.car.honda.clarity_angle.protocol import DRIVE, STANDBY
from opendbc.sunnypilot.car.honda.clarity_angle.sender import AngleSender
from opendbc.sunnypilot.car.honda.values_ext import HondaFlagsSP, HondaSafetyFlagsSP
from opendbc.sunnypilot.car.interfaces import setup_interfaces

ANGLE_FW = b'39990+TRW+A020\x00\x00'
STOCK_FW = b'39990-TRW-A020\x00\x00'
TORQUE_FW = (b'39990-TRW,A020\x00\x00', b'39990,TRW,A020\x00\x00')
SteerControlType = structs.CarParams.SteerControlType


def make_params(fw=ANGLE_FW, enabled=True, candidate=CAR.HONDA_CLARITY, pedal=True, logging_fw=()):
  """as get_car does"""
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x184] = 8  # what marks a Honda as a hybrid
  if pedal:
    fingerprint[0][0x201] = 6
  car_fw = [structs.CarParams.CarFw(ecu="eps", fwVersion=fw, address=0x18da30f1)]
  car_fw += [structs.CarParams.CarFw(ecu="eps", fwVersion=v, address=0x18da30f1, logging=True) for v in logging_fw]
  CarInterface = interfaces[candidate]
  CP = CarInterface.get_params(candidate, fingerprint, car_fw, alpha_long=False, is_release=False, docs=False)
  CP.carFw = car_fw
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, car_fw, alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{ANGLE_MODE_PARAM: str(int(enabled))}] if enabled is not None else [])
  return CP, CP_SP


class Clarity:
  """the car interface with the EPS's messages, 100 Hz"""
  def __init__(self, **kwargs):
    self.CP, self.CP_SP = make_params(**kwargs)
    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.CP_SP)
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.frame = 0
    self.angle, self.published, self.speed, self.torque, self.steer_status = 0., 0., 15., 0., 0
    self.linear_angle = {"REF_LATCHED": 1}
    self.eps_status = {"LAYOUT_4": 1, "STEERING": 1, "ACTIVE_MODE": 1, "BUILD_ID": 0x16}

  def update(self, frames=1, send_angle=True, send_status=True):
    for _ in range(frames):
      self.frame += 1
      # everything else the car sends, as zeros
      sent = {"ENGINE_DATA", "WHEEL_SPEEDS", "STEERING_SENSORS", "STEER_STATUS", "EPS_LINEAR_ANGLE", "EPS_CAL_STATUS"}
      msgs = [self.packer.make_can_msg(state.name, parser.bus, {}) for parser in self.CI.can_parsers.values() if parser is not None
              for state in parser.message_states.values() if state.name not in sent]
      msgs += [self.packer.make_can_msg("ENGINE_DATA", 0, {"XMISSION_SPEED": self.speed * 3.6}),
              self.packer.make_can_msg("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.speed * 3.6 for w in ("FL", "FR", "RL", "RR")}),
              self.packer.make_can_msg("STEERING_SENSORS", 0, {"STEER_ANGLE": self.published}),
              self.packer.make_can_msg("STEER_STATUS", 0, {"STEER_TORQUE_SENSOR": self.torque, "STEER_STATUS": self.steer_status})]
      if send_angle:
        msgs.append(self.packer.make_can_msg("EPS_LINEAR_ANGLE", 0, {"LINEAR_ANGLE": self.angle, "PUBLISHED_ANGLE": self.published, **self.linear_angle}))
      if send_status and self.frame % 2:
        msgs.append(self.packer.make_can_msg("EPS_CAL_STATUS", 0, self.eps_status))
      CS, _ = self.CI.update([(self.frame * 10_000_000, msgs)])
    return CS

  def control(self, desired=0., lat_active=True):
    CC = structs.CarControl(enabled=lat_active, latActive=lat_active)
    CC.actuators.steeringAngleDeg = desired
    CC.actuators.torque = 0.5
    out, sends = self.CI.apply(CC.as_reader(), structs.CarControlSP(), self.frame * 10_000_000)
    msgs = [bytes(dat) for addr, dat, _ in sends if addr == 0xE4]
    assert len(msgs) == 1
    return out, msgs[0]


def target(msg):
  return int.from_bytes(msg[:2], "big", signed=True)


class TestClarityAngleMode(unittest.TestCase):
  def test_needs_the_firmware_and_the_setting(self):
    CP, CP_SP = make_params()
    self.assertEqual(CP.steerControlType, SteerControlType.angle)
    self.assertTrue(CP_SP.flags & HondaFlagsSP.CLARITY_ANGLE)
    self.assertFalse(CP.dashcamOnly)

    for fw, enabled in [(ANGLE_FW, False), (ANGLE_FW, None), (STOCK_FW, True)] + [(fw, True) for fw in TORQUE_FW]:
      with self.subTest(fw=fw, enabled=enabled):
        CP, CP_SP = make_params(fw, enabled)
        self.assertEqual(CP.steerControlType, SteerControlType.torque)
        self.assertFalse(CP_SP.flags & HondaFlagsSP.CLARITY_ANGLE)
        self.assertFalse(CP_SP.safetyParam & HondaSafetyFlagsSP.CLARITY_ANGLE)

  def test_setting_changes_nothing_for_other_firmware_and_cars(self):
    for candidate, fws in ((CAR.HONDA_CLARITY, (STOCK_FW, *TORQUE_FW)), (CAR.HONDA_CIVIC, (b'39990-TBA-A030\x00\x00', b'39990+TBA+A030\x00\x00')),
                           (CAR.HONDA_CRV_5G, (b'39990-TLA-A040\x00\x00',))):
      for fw in fws:
        with self.subTest(candidate=candidate, fw=fw):
          off, on = make_params(fw, False, candidate), make_params(fw, True, candidate)
          self.assertEqual(off[0].to_dict() if hasattr(off[0], "to_dict") else str(off[0]), on[0].to_dict() if hasattr(on[0], "to_dict") else str(on[0]))
          self.assertEqual(off[1], on[1])

  def test_angle_firmware_with_the_setting_off_is_a_stock_eps(self):
    (CP, CP_SP), (CP_stock, CP_SP_stock) = make_params(ANGLE_FW, False), make_params(STOCK_FW, False)
    self.assertEqual(list(CP.lateralTuning.pid.kpV), list(CP_stock.lateralTuning.pid.kpV))
    self.assertEqual(list(CP.lateralTuning.pid.kiV), list(CP_stock.lateralTuning.pid.kiV))
    self.assertEqual(CP_SP, CP_SP_stock)
    car, stock = Clarity(fw=ANGLE_FW, enabled=False), Clarity(fw=STOCK_FW, enabled=False)
    for _ in range(50):
      car.update()
      stock.update()
      self.assertEqual(car.control()[1], stock.control()[1])

  def test_unknown_angle_firmware_is_dashcam(self):
    for enabled in (False, True):
      CP, CP_SP = make_params(b'39990+TRW+A030\x00\x00', enabled)
      self.assertTrue(CP.dashcamOnly)
      self.assertFalse(CP_SP.flags & HondaFlagsSP.CLARITY_ANGLE)

  def test_logging_only_records_are_ignored(self):
    CP, CP_SP = make_params(logging_fw=(b'\x0c+BK8K234591D', STOCK_FW))
    self.assertFalse(CP.dashcamOnly)
    self.assertTrue(CP_SP.flags & HondaFlagsSP.CLARITY_ANGLE)
    CP, CP_SP = make_params(STOCK_FW, logging_fw=(ANGLE_FW,))
    self.assertFalse(CP_SP.flags & HondaFlagsSP.CLARITY_ANGLE)

  def test_keeps_the_pedal_and_the_brake_ceiling(self):
    shared = HondaSafetyFlagsSP.NIDEC_HYBRID | HondaSafetyFlagsSP.CLARITY_BRAKE | HondaSafetyFlagsSP.CLARITY_ANGLE
    self.assertEqual(make_params()[1].safetyParam, shared | HondaSafetyFlagsSP.GAS_INTERCEPTOR)
    self.assertEqual(make_params(pedal=False)[1].safetyParam, shared)


class TestClarityAngleCarState(unittest.TestCase):
  def test_steers_in_the_linear_angle(self):
    car = Clarity()
    car.angle, car.published = 120., 111.6
    CS = car.update(10)
    self.assertFalse(CS.steerFaultTemporary)
    self.assertTrue(CS.canValid)
    self.assertAlmostEqual(CS.steeringAngleDeg, 120., places=1)

  def test_supported_builds(self):
    for build in range(256):
      car = Clarity()
      car.eps_status["BUILD_ID"] = build
      self.assertEqual(car.update(6).steerFaultTemporary, build not in (0x15, 0x16), hex(build))

  def test_status_faults(self):
    for change, fault in (({"LAYOUT_4": 0}, "unsupported_build"), ({"ACTIVE_MODE": 0}, "inactive_mode"),
                          ({"FAULT": 1, "REASON": 4}, "angle_fault JUMP"), ({"FAULT": 1, "REASON": 15}, "angle_fault REASON_15")):
      with self.subTest(fault=fault):
        car = Clarity()
        self.assertFalse(car.update(10).steerFaultTemporary)
        good = dict(car.eps_status)
        car.eps_status.update(change)
        self.assertTrue(car.update(2).steerFaultTemporary)
        self.assertEqual(car.CI.CS.eps_status.fault, fault)
        self.assertEqual(car.control(5.)[1][2], STANDBY)
        car.eps_status = good
        self.assertFalse(car.update(2).steerFaultTemporary)

  def test_missing_messages_never_steer(self):
    for angle, eps_status in ((False, True), (True, False), (False, False)):
      car = Clarity()
      for _ in range(100):
        CS = car.update(send_angle=angle, send_status=eps_status)
        self.assertTrue(CS.steerFaultTemporary)
        self.assertEqual(car.control(5.)[1][2], STANDBY)
      self.assertTrue(CS.canValid)
    self.assertEqual((car.CI.CS.eps_status.fault, car.CI.CS.linear_angle.fault), ("no_status", "no_angle"))

  def test_status_lost(self):
    car = Clarity()
    car.update(11)
    self.assertFalse(car.update(status.STATUS_TIMEOUT, send_status=False).steerFaultTemporary)
    self.assertTrue(car.update(send_status=False).steerFaultTemporary)
    self.assertFalse(car.update(2).steerFaultTemporary)

  def test_stale_angle_stops_steering_before_the_fault(self):
    car = Clarity()
    car.angle = car.published = 5.
    car.update(10)
    self.assertEqual(car.control(5.)[1][2], DRIVE)
    for frame in range(1, 10):
      CS = car.update(send_angle=False)
      self.assertEqual(car.control(5.)[1][2], DRIVE if frame <= status.ANGLE_SEND_TIMEOUT else STANDBY, frame)
      self.assertEqual(CS.steerFaultTemporary, frame > status.ANGLE_TIMEOUT, frame)
      self.assertAlmostEqual(CS.steeringAngleDeg, 5., places=1)

  def test_unaligned_or_implausible_angle(self):
    car = Clarity()
    car.linear_angle["REF_LATCHED"] = 0
    self.assertTrue(car.update(10).steerFaultTemporary)
    car.linear_angle["REF_LATCHED"] = 1
    self.assertFalse(car.update().steerFaultTemporary)

    car.angle, car.published = 8., -8.  # a sign error
    self.assertFalse(car.update(status.MISMATCH_TIMEOUT - 1).steerFaultTemporary)
    self.assertTrue(car.update().steerFaultTemporary)
    self.assertEqual(car.CI.CS.linear_angle.fault, "angle_mismatch")

  def test_request_the_eps_ignores_is_a_fault(self):
    car = Clarity()
    car.eps_status.update({"STEERING": 0, "REASON": 8})
    self.assertFalse(car.update(50).steerFaultTemporary)  # not asked yet
    faults = []
    for _ in range(status.LOOP_START_TIMEOUT + 3):
      car.control(5.)
      faults.append(car.update().steerFaultTemporary)
    # one STANDBY frame, then it asks again
    self.assertEqual(faults, [False] * status.LOOP_START_TIMEOUT + [True, False, False])

  def test_hard_press_is_a_fault_only_in_angle_mode(self):
    for enabled in (False, True):
      car = Clarity(enabled=enabled)
      self.assertFalse(car.update(10).steerFaultTemporary)
      car.steer_status = 4
      self.assertEqual(car.update().steerFaultTemporary, enabled)
      if enabled:
        self.assertEqual(car.control(5.)[1][2], STANDBY)
      car.steer_status = 0
      self.assertFalse(car.update().steerFaultTemporary)

  def test_steering_pressed(self):
    car = Clarity()
    for torque, frames, pressed in ((1500, 5, False), (1600, 1, True), (700, 50, True), (600, 9, True), (600, 1, False), (1500, 5, False)):
      car.torque = torque
      self.assertEqual(car.update(frames).steeringPressed, pressed, torque)
    # harder in a sharp turn
    car.angle = car.published = 60.
    car.torque = 1900
    self.assertFalse(car.update(5).steeringPressed)
    car.torque = -2100
    self.assertTrue(car.update().steeringPressed)

  def test_messages_ignored_with_the_setting_off(self):
    car = Clarity(enabled=False)
    car.angle, car.published = 60., 50.
    CS = car.update(10)
    self.assertAlmostEqual(CS.steeringAngleDeg, 50., places=1)
    self.assertFalse(CS.steerFaultTemporary)


class TestClarityAngleCarController(unittest.TestCase):
  def test_frames(self):
    car = Clarity()
    car.update(10)
    out, msg = car.control(5., lat_active=False)
    self.assertEqual((target(msg), msg[2], msg[3]), (0, STANDBY, 0))
    for i in range(300):
      car.update()
      out, msg = car.control(5.)
      self.assertEqual((msg[2], msg[3]), (DRIVE, 0))
      self.assertEqual(out.torque, 0.)
      self.assertAlmostEqual(out.steeringAngleDeg, target(msg) / -10., delta=0.051)
      if i == 0:
        self.assertEqual(target(msg), 0)  # starts at the wheel
      car.angle = car.published = target(msg) / -10.
    self.assertEqual(target(msg), -50)

  def test_a_press_changes_nothing(self):
    car = Clarity()
    car.update(10)
    for _ in range(300):
      car.update()
      car.control(5.)
    car.torque, car.angle, car.published = 3000, -8., -8.
    for _ in range(50):
      self.assertTrue(car.update().steeringPressed)
      msg = car.control(5.)[1]
      self.assertEqual((target(msg), msg[2]), (-50, DRIVE))

  def test_no_steering_at_a_stop(self):
    car = Clarity()
    for speed, byte2 in ((15., DRIVE), (0.3, STANDBY), (0., STANDBY), (1., DRIVE)):
      car.speed = speed
      car.update(200)
      self.assertEqual(car.control(5.)[1][2], byte2, speed)

  def test_torque_frames_never_carry_the_marker(self):
    for fw in (ANGLE_FW, STOCK_FW, *TORQUE_FW):
      car = Clarity(fw=fw, enabled=False)
      car.update(10)
      for lat_active in (False, True):
        for _ in range(100):
          msg = car.control(lat_active=lat_active)[1]
          self.assertEqual(msg[2] & 0x7F, 0)
          self.assertEqual(msg[2] >> 7, lat_active)

  def test_target_stays_within_the_eps_slew(self):
    # m/s, deg/s: the fastest target the EPS follows
    for speed, slew in ((5, 170), (8, 170), (10, 143.9), (12, 103.1), (14, 78.5), (16, 62.6), (18, 51.6), (20, 43.8), (25, 31.8), (30, 25.3)):
      with self.subTest(speed=speed):
        sender, raw = AngleSender(), [0]
        for desired in (500., -500.):
          for _ in range(300):
            target_raw = sender.update(True, desired, raw[-1] / -10., 0., speed)
            assert target_raw is not None
            raw.append(target_raw)
        for frames in (1, 10):
          fastest = max(abs(b - a) for a, b in zip(raw[:-frames], raw[frames:], strict=True))
          self.assertGreater(fastest, 0)
          self.assertLessEqual(fastest, slew * 0.1 * frames + 1)


if __name__ == "__main__":
  unittest.main()
