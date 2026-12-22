"""Clarity angle mode's part of carState"""
import math

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.sunnypilot.car.honda.clarity_angle.mode import angle_mode
from opendbc.sunnypilot.car.honda.clarity_angle.status import EpsStatus, LinearAngle

# The EPS handles the override itself, steeringPressed only reports it. In sharp turns the torque sensor reads up to 1600
# hands-off, so the levels rise with the angle. Two levels keep a held press from flickering.
PRESS_START = 1560
PRESS_END = 624
PRESS_RELEASE_TIME = 0.1  # s under PRESS_END
PRESS_SCALE_BP, PRESS_SCALE_V = [5., 15., 45.], [1., 1.08, 1.28]  # deg

STEER_STATUS_HARD_PRESS = 4  # the EPS stops steering, and panda blocks targets, while it reports this

# messages only this EPS sends, so a missing one is a steering fault (status.py) and not a CAN error
CLARITY_ANGLE_MESSAGES = [("EPS_CAL_STATUS", math.nan), ("EPS_LINEAR_ANGLE", math.nan)]


class ClarityAngleCarState:
  def __init__(self, CP_SP: structs.CarParamsSP):
    self.clarity_angle = angle_mode(CP_SP)
    self.eps_status = EpsStatus()
    self.linear_angle = LinearAngle()
    self.press_below_frames = 0
    self.press = False
    self.hard_press = False

  @property
  def clarity_angle_ready(self) -> bool:
    return self.eps_status.fault == "" and self.linear_angle.ready and not self.hard_press

  def update_clarity_angle(self, ret: structs.CarState, cp) -> None:
    if not self.clarity_angle:
      return

    status_fault = self.eps_status.update(cp)
    angle_fault = self.linear_angle.update(cp)
    self.hard_press = cp.vl["STEER_STATUS"]["STEER_STATUS"] == STEER_STATUS_HARD_PRESS
    if status_fault or angle_fault or self.hard_press:
      ret.steerFaultTemporary = True

    scale = float(np.interp(abs(ret.steeringAngleDeg), PRESS_SCALE_BP, PRESS_SCALE_V))
    ret.steeringPressed = self._update_press(abs(ret.steeringTorque) / scale)

    # never back to 0x14A once this angle was seen: it goes through the variable-ratio map
    if self.linear_angle.seen:
      ret.steeringAngleDeg = self.linear_angle.angle

  def _update_press(self, torque: float) -> bool:
    self.press_below_frames = self.press_below_frames + 1 if torque < PRESS_END else 0
    if self.press:
      self.press = self.press_below_frames * DT_CTRL < PRESS_RELEASE_TIME - 1e-6
    else:
      self.press = torque > PRESS_START
    return self.press
