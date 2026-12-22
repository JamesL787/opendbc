"""Clarity angle mode's part of the car controller"""
from opendbc.car import structs
from opendbc.sunnypilot.car.honda.clarity_angle.mode import angle_mode
from opendbc.sunnypilot.car.honda.clarity_angle.protocol import DRIVE, STANDBY
from opendbc.sunnypilot.car.honda.clarity_angle.sender import MIN_STEER_SPEED, AngleSender


def create_angle_control(packer, bus: int, target: int | None):
  values = {
    "STEER_TORQUE": 0 if target is None else target,
    "SET_ME_X00": STANDBY if target is None else DRIVE,  # byte 2 without the torque request bit
  }
  return packer.make_can_msg("STEERING_CONTROL", bus, values)


class ClarityAngleCarController:
  def __init__(self, CP_SP: structs.CarParamsSP):
    self.clarity_angle = angle_mode(CP_SP)
    self.angle_sender = AngleSender()

  def update_clarity_angle(self, CC: structs.CarControl, CS, packer, bus: int):
    steer = CC.latActive and CS.clarity_angle_ready and CS.out.vEgo >= MIN_STEER_SPEED
    target = self.angle_sender.update(steer, CC.actuators.steeringAngleDeg, CS.out.steeringAngleDeg, CS.out.steeringRateDeg, CS.out.vEgo)
    CS.eps_status.note_request(target is not None)
    return create_angle_control(packer, bus, target)
