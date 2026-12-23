"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Angle steering for Honda EPS units running angle firmware, identified by '+' separators in the EPS version (39990+TRW+A020).
The EPS closes the angle loop and handles driver override itself. Any other frame gets the stock torque behavior.

STEERING_CONTROL: byte 2 marks an angle frame with a value the stock camera never sends, and bytes 0-1 carry the target.
EPS_LINEAR_ANGLE: the measured angle. It is linear with the rack, unlike STEER_ANGLE on a variable ratio rack.
EPS_ANGLE_STATUS: the firmware build, the active mode, and whether the angle loop is running.
"""
import numpy as np

from opendbc.can.parser import CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.honda.values import CAR
from opendbc.car.lateral import ISO_LATERAL_ACCEL, MAX_LATERAL_ACCEL, MAX_LATERAL_JERK
from opendbc.sunnypilot.car.honda.values_ext import HondaFlagsSP, HondaSafetyFlagsSP

SteerControlType = structs.CarParams.SteerControlType

ANGLE_EPS_CARS = (CAR.HONDA_CLARITY,)
SUPPORTED_BUILDS = (0x15, 0x16)

# STEERING_CONTROL byte 2
STANDBY = 0x0D
DRIVE = 0x4C

# Measured on the road, must match HONDA_EPS_ANGLE_PARAMS in safety
STEER_RATIO = 17.38
WHEELBASE = 2.75
SLIP_FACTOR = -0.00049
MAX_ANGLE = 578.4  # deg

# 90% of the 170 deg/s that the EPS can track, and well under the 4 deg step that it rejects
MAX_ANGLE_DELTA = 1.53  # deg per frame

# Target trajectory limits, eased in over ENGAGE_TIME
SPEED_BP = [0., 5., 10., 15., 20., 30.]
ANGLE_RATE_V = [150., 150., 100., 60., 40., 25.]      # deg/s
ANGLE_ACCEL_V = [450., 600., 450., 300., 225., 180.]  # deg/s^2
ENGAGE_TIME = 1.25  # s
ENGAGE_MIN_LIMIT = 0.15

# In 100 Hz frames
STATUS_TIMEOUT = 50
LOOP_START_TIMEOUT = 10
ANGLE_TIMEOUT = 3  # stop steering before safety's 50 ms timeout
MISMATCH_TIMEOUT = 10


def is_angle_eps(candidate: str, car_fw: list[structs.CarParams.CarFw]) -> bool:
  return candidate in ANGLE_EPS_CARS and any(fw.ecu == "eps" and fw.fwVersion.count(b"+") == 2 for fw in car_fw)


def init_angle_mode(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
  CP.steerControlType = SteerControlType.angle
  CP.steerRatio = STEER_RATIO
  CP.maxLateralAccel = ISO_LATERAL_ACCEL
  CP_SP.safetyParam |= HondaSafetyFlagsSP.EPS_ANGLE


def angle_mode(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> bool:
  return bool(CP_SP.flags & HondaFlagsSP.EPS_ANGLE) and CP.steerControlType == SteerControlType.angle


def get_max_angle(v_ego: float, lateral_accel: float = MAX_LATERAL_ACCEL) -> float:
  v_ego = max(v_ego, 1.)
  return float(np.degrees(lateral_accel / v_ego ** 2 * STEER_RATIO * WHEELBASE * (1. - SLIP_FACTOR * v_ego ** 2)))


class EpsAngleState:
  def __init__(self):
    self.angle_deg = 0.
    self.angle_seen = False
    self.ready = False
    self.request_sent = False  # set by the car controller

    self.angle_ts = 0
    self.status_ts = 0
    self.angle_age = 0
    self.status_age = 0
    self.mismatch_frames = 0
    self.not_running_frames = 0

  @staticmethod
  def get_messages(CP_SP: structs.CarParamsSP) -> list[tuple[str, float]]:
    # Not required for a valid bus: a missing message is a steering fault instead
    if CP_SP.flags & HondaFlagsSP.EPS_ANGLE:
      return [("EPS_LINEAR_ANGLE", float('nan')), ("EPS_ANGLE_STATUS", float('nan'))]
    return []

  def update(self, cp: CANParser) -> None:
    self.ready = self._update_angle(cp) and self._update_status(cp)

  def _update_angle(self, cp: CANParser) -> bool:
    msg = cp.vl["EPS_LINEAR_ANGLE"]
    ts = cp.ts_nanos["EPS_LINEAR_ANGLE"]["LINEAR_ANGLE"]
    self.angle_age = 0 if ts != self.angle_ts else self.angle_age + 1

    if ts != self.angle_ts:
      self.angle_ts = ts
      self.angle_seen = True
      self.angle_deg = msg["LINEAR_ANGLE"]
      # The two differ by the variable ratio only, anything more is a bad reference in the EPS
      mismatch = abs(self.angle_deg - msg["PUBLISHED_ANGLE"]) > 10. + 0.25 * abs(msg["PUBLISHED_ANGLE"])
      self.mismatch_frames = self.mismatch_frames + 1 if mismatch else 0

    return (self.angle_seen and self.angle_age <= ANGLE_TIMEOUT and msg["REF_LATCHED"] == 1 and
            self.mismatch_frames < MISMATCH_TIMEOUT)

  def _update_status(self, cp: CANParser) -> bool:
    msg = cp.vl["EPS_ANGLE_STATUS"]
    ts = cp.ts_nanos["EPS_ANGLE_STATUS"]["BUILD_ID"]
    self.status_age = 0 if ts != self.status_ts else self.status_age + 1
    self.status_ts = ts

    # The loop has to start soon after steering is requested. It keeps running through a driver override.
    not_running = self.request_sent and not msg["LOOP_RUNNING"]
    self.not_running_frames = self.not_running_frames + 1 if not_running else 0

    return (ts != 0 and self.status_age <= STATUS_TIMEOUT and msg["LAYOUT"] == 1 and msg["BUILD_ID"] in SUPPORTED_BUILDS and
            msg["ACTIVE_MODE"] == 1 and not msg["LOOP_FAULT"] and self.not_running_frames <= LOOP_START_TIMEOUT)


class EpsAngleCarController:
  def __init__(self):
    self.angle_steering = False
    self.angle_active_frames = 0
    self.angle_target = 0.      # rate and acceleration limited target
    self.angle_target_rate = 0.
    self.apply_angle = 0.       # what is sent

  def update_eps_angle(self, lat_active: bool, desired_angle: float, CS) -> tuple[bool, float]:
    v_ego = CS.out.vEgo
    measured_angle = CS.out.steeringAngleDeg
    max_angle = min(get_max_angle(v_ego), MAX_ANGLE)

    # Safety blocks a target outside the limit, so wait for the wheel to be inside it
    self.angle_steering = lat_active and CS.eps_angle.ready and (self.angle_steering or abs(measured_angle) <= max_angle)
    CS.eps_angle.request_sent = self.angle_steering

    if not self.angle_steering:
      self.angle_active_frames = 0
      self.angle_target = self.apply_angle = measured_angle
      self.angle_target_rate = CS.out.steeringRateDeg
      return False, self.apply_angle

    if self.angle_active_frames == 0:
      self.apply_angle = measured_angle
    self.angle_active_frames += 1
    engaged = min(self.angle_active_frames * DT_CTRL / ENGAGE_TIME, 1.)
    engaged_prev = min((self.angle_active_frames - 1) * DT_CTRL / ENGAGE_TIME, 1.)
    limit_scale = ENGAGE_MIN_LIMIT + (1. - ENGAGE_MIN_LIMIT) * engaged_prev

    max_delta = min(get_max_angle(v_ego, MAX_LATERAL_JERK) * DT_CTRL, MAX_ANGLE_DELTA)
    max_rate = limit_scale * min(float(np.interp(v_ego, SPEED_BP, ANGLE_RATE_V)), max_delta / DT_CTRL)
    max_rate_delta = limit_scale * float(np.interp(v_ego, SPEED_BP, ANGLE_ACCEL_V)) * DT_CTRL

    # Fastest rate that can still stop at the desired angle
    error = float(np.clip(desired_angle, -max_angle, max_angle)) - self.angle_target
    stopping_rate = max_rate_delta * (np.sqrt(0.25 + 2. * abs(error) / (max_rate_delta * DT_CTRL)) - 0.5)
    desired_rate = float(np.sign(error)) * min(max_rate, stopping_rate, abs(error) / DT_CTRL)
    self.angle_target_rate += float(np.clip(desired_rate - self.angle_target_rate, -max_rate_delta, max_rate_delta))
    self.angle_target_rate = float(np.clip(self.angle_target_rate, -max_delta / DT_CTRL, max_delta / DT_CTRL))
    self.angle_target += self.angle_target_rate * DT_CTRL

    # The EPS pushes in proportion to the error, so blend from the measured angle to ease in the effort
    blend = engaged ** 2 * (3. - 2. * engaged)
    apply_angle = measured_angle + blend * (self.angle_target - measured_angle)
    apply_angle = self.apply_angle + float(np.clip(apply_angle - self.apply_angle, -max_delta, max_delta))
    self.apply_angle = float(np.clip(apply_angle, -max_angle, max_angle))
    return True, self.apply_angle


def create_angle_steering_control(packer, bus: int, steering: bool, angle: float):
  return packer.make_can_msg("STEERING_CONTROL", bus, {
    "STEER_TORQUE": round(-10. * angle) if steering else 0,  # the target, in 0.1 deg
    "SET_ME_X00": DRIVE if steering else STANDBY,
  })
