"""Turns openpilot's desired angle into the 0xE4 angle target.

The target moves as a trajectory with a limited rate and acceleration that brakes ahead of the desired angle, so it does not
overshoot. Every limit is inside panda's (honda.h honda_clarity_angle_checks) and inside the EPS's own, which rejects a
target that jumps:
  - |target| <= the 3.6 m/s^2 angle of the vehicle model
  - per-frame step <= the 3.6 m/s^3 jerk step, 0.6 x the EPS's jump threshold and 0.9 x its reference slew
On engage the trajectory starts at the wheel with the wheel's own rate, and the sent angle is blended from the wheel to the
trajectory over ENGAGE_TIME so the EPS takes hold gently.
"""
import math

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import MAX_LATERAL_ACCEL
from opendbc.sunnypilot.car.honda.clarity_angle.mode import STEER_RATIO
from opendbc.sunnypilot.car.honda.clarity_angle.protocol import RAW_PER_DEG

# The vehicle model of panda's angle limit, the same numbers as HONDA_CLARITY_STEERING_PARAMS in honda.h. The slip factor is
# the more cautious of two measured cars.
SLIP_FACTOR = -0.00049
WHEELBASE = 2.75
MAX_ANGLE = 578.4  # deg

# EPS limits
JUMP_BP, JUMP_V = [5., 15.], [4., 1.]  # m/s, deg per 10 ms
SLEW_BP = [8., 10., 12., 15., 20., 25., 30.]
SLEW_V = [170., 143.9, 103.1, 69.7, 43.8, 31.8, 25.3]  # deg/s

# target trajectory
TARGET_BP = [0., 5., 10., 15., 20., 30.]
TARGET_RATE_V = [150., 150., 100., 60., 40., 25.]  # deg/s
TARGET_ACCEL_V = [450., 600., 450., 300., 225., 180.]  # deg/s^2

ENGAGE_TIME = 1.25  # s
ENGAGE_FLOOR = 0.15  # share of the rate and acceleration limits available on the first frame

MIN_STEER_SPEED = 1. * CV.MPH_TO_MS


def max_angle(v_ego: float) -> float:
  """steering wheel angle (deg) at MAX_LATERAL_ACCEL (~3.6 m/s^2), as panda computes it"""
  v = max(v_ego, 1.)
  curvature = MAX_LATERAL_ACCEL / v ** 2
  return min(math.degrees(curvature * STEER_RATIO * WHEELBASE * (1. - SLIP_FACTOR * v ** 2)), MAX_ANGLE)


def max_angle_step(v_ego: float) -> float:
  """largest change of the target in one frame (deg). The jerk limit equals the accel limit, so it is max_angle per second."""
  jump = 0.6 * float(np.interp(v_ego, JUMP_BP, JUMP_V))
  slew = 0.9 * float(np.interp(v_ego, SLEW_BP, SLEW_V)) * DT_CTRL
  return min(jump, slew, max_angle(v_ego) * DT_CTRL)


class AngleSender:
  def __init__(self):
    self.active_frames = 0  # frames steered since engage, 0 = not steering
    self.trajectory = 0.  # deg
    self.trajectory_rate = 0.  # deg/s
    self.angle = 0.  # deg, the target sent

  def update(self, steer: bool, desired: float, measured: float, measured_rate: float, v_ego: float) -> int | None:
    """returns the raw 0xE4 target, or None while not steering"""
    limit = max_angle(v_ego)

    # panda only accepts a first target next to the wheel and inside the limit, so wait for the wheel to come inside
    if self.active_frames == 0 and abs(measured) > limit:
      steer = False

    if not steer or self.active_frames == 0:
      self.active_frames = 0
      self.trajectory, self.trajectory_rate, self.angle = measured, measured_rate, measured
    if not steer:
      return None

    engaged = min(1., self.active_frames * DT_CTRL / ENGAGE_TIME)
    self._update_trajectory(float(np.clip(desired, -limit, limit)), v_ego, ENGAGE_FLOOR + (1. - ENGAGE_FLOOR) * engaged)

    # smoothstep from the wheel to the trajectory
    self.active_frames += 1
    x = min(1., self.active_frames * DT_CTRL / ENGAGE_TIME)
    blend = x * x * (3. - 2. * x)
    angle = measured + blend * (self.trajectory - measured)

    step = max_angle_step(v_ego)
    self.angle = float(np.clip(np.clip(angle, self.angle - step, self.angle + step), -limit, limit))
    return round(self.angle * RAW_PER_DEG)

  def _update_trajectory(self, target: float, v_ego: float, scale: float) -> None:
    max_rate = max_angle_step(v_ego) / DT_CTRL
    rate_limit = scale * min(float(np.interp(v_ego, TARGET_BP, TARGET_RATE_V)), max_rate)
    accel_step = scale * float(np.interp(v_ego, TARGET_BP, TARGET_ACCEL_V)) * DT_CTRL  # deg/s per frame

    # the fastest rate that still stops on the target when it falls by accel_step every frame
    error = target - self.trajectory
    braking_rate = accel_step * (math.sqrt(0.25 + 2. * abs(error) / (accel_step * DT_CTRL)) - 0.5)
    rate = math.copysign(min(rate_limit, braking_rate, abs(error) / DT_CTRL), error)

    # rate_limit only shapes the wanted rate, so a wheel already turning faster at engage slows at accel_step
    rate = float(np.clip(rate, self.trajectory_rate - accel_step, self.trajectory_rate + accel_step))
    self.trajectory_rate = float(np.clip(rate, -max_rate, max_rate))
    self.trajectory += self.trajectory_rate * DT_CTRL
