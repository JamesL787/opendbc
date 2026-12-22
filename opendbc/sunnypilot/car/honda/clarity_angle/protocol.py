"""Wire protocol of the Clarity's angle-capable EPS firmware (39990+TRW+A020), builds 0x15 and 0x16.

0xE4 STEERING_CONTROL, openpilot -> EPS, 100 Hz. Bytes 0-1 are a steering wheel angle target, 0.1 deg per bit with the sign
  of 0x14A STEER_ANGLE (raw = -10 x deg). Byte 2 marks the frame as an angle frame with bits 3:2 = 3 while the torque request
  bit (bit 7) stays 0. The stock camera never sends that, and any other EPS firmware reads it as "no steering requested".
    DRIVE   0x4C  steer to the target
    STANDBY 0x0D  not steering, target 0. The EPS picks its angle tables while the LKAS is idle, so this is sent whenever
                  openpilot is not steering.
  Byte 3 is 0.
0x6A2 EPS_LINEAR_ANGLE, EPS -> openpilot, 100 Hz: the measured angle in the units of the target. It is the rack angle in
  steering wheel degrees at the on-center ratio, before the variable-ratio map that 0x14A goes through.
0x6A4 EPS_CAL_STATUS, EPS -> openpilot, 50 Hz: which build is running, in which mode, and why it is not steering.

The EPS owns the driver override: it lets go of the wheel by itself, so openpilot keeps sending DRIVE with its plan.
"""
from enum import IntEnum

# An explicit list rather than "0x15 and newer": a build that is not in it never steers. 0x16 is 0x15 with a faster return
# after a driver override, which is entirely inside the EPS.
SUPPORTED_BUILDS = frozenset({0x15, 0x16})

DRIVE = 0x4C
STANDBY = 0x0D

RAW_PER_DEG = -10.0

MODE_ANGLE = 1  # EPS_CAL_STATUS ACTIVE_MODE


class Reason(IntEnum):
  """EPS_CAL_STATUS REASON: why the EPS is not steering"""
  STEERING = 0
  NO_REQUEST = 1
  MODE_SWITCH_PENDING = 2
  PROTOCOL = 3
  JUMP = 4
  STALE = 5
  ANGLE_INVALID = 6
  AUTHORITY_ZERO = 7
  STOCK_LKAS_NOT_ENGAGED = 8


def reason_name(reason: int) -> str:
  try:
    return Reason(reason).name
  except ValueError:
    return f"REASON_{reason}"
