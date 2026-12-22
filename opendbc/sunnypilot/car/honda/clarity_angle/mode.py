"""Startup choice of the Clarity's angle mode.

It needs the angle-capable EPS firmware, which reports '+' in both separators of its part number, and the
HondaClarityAngleMode setting (default off). With the setting off that firmware steers by torque like a stock EPS and
gets the stock tune. Torque-modified (',') and stock ('-') firmware never enter angle mode, whatever the setting says.
"""
from opendbc.car import structs
from opendbc.car.honda.values import CAR
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.sunnypilot.car.honda.values_ext import HondaFlagsSP, HondaSafetyFlagsSP

ANGLE_MODE_PARAM = "HondaClarityAngleMode"
ANGLE_EPS_FW = frozenset({b'39990+TRW+A020\x00\x00'})

# paramsd's learned on-center ratio in the units of EPS_LINEAR_ANGLE. Panda uses it too (honda.h).
STEER_RATIO = 17.38


def _eps_fw(car_fw) -> list[bytes]:
  # logging-only queries can return other identifiers of the same EPS
  return [fw.fwVersion for fw in car_fw if fw.ecu == "eps" and not fw.logging]


def is_unknown_angle_eps(car_fw) -> bool:
  """A '+' image this code was not written for"""
  return any(b"+" in fw and fw not in ANGLE_EPS_FW for fw in _eps_fw(car_fw))


def has_angle_eps(CP: structs.CarParams) -> bool:
  versions = _eps_fw(CP.carFw)
  return CP.carFingerprint == CAR.HONDA_CLARITY and len(versions) > 0 and all(fw in ANGLE_EPS_FW for fw in versions)


def angle_mode(CP_SP: structs.CarParamsSP) -> bool:
  return bool(CP_SP.flags & HondaFlagsSP.CLARITY_ANGLE)


def initialize_angle_mode(CP: structs.CarParams, CP_SP: structs.CarParamsSP, requested: bool) -> None:
  if not requested or CP.dashcamOnly or not has_angle_eps(CP):
    return

  CP_SP.flags |= HondaFlagsSP.CLARITY_ANGLE.value
  CP_SP.safetyParam |= HondaSafetyFlagsSP.CLARITY_ANGLE
  CP.steerControlType = structs.CarParams.SteerControlType.angle
  CP.steerRatio = STEER_RATIO
  CP.maxLateralAccel = ISO_LATERAL_ACCEL  # only scales the UI's torque bar in angle mode
  CP.steerAtStandstill = True  # the EPS steers down to a stop; the sender stops at MIN_STEER_SPEED
  CP.minSteerSpeed = -1.
