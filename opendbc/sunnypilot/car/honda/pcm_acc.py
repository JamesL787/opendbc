"""
Clarity with a pedal interceptor: keep the PCM in ACC while openpilot is engaged.

openpilot normally cancels the PCM's own cruise the moment it engages on a car without PCM cruise. Out of ACC the
hybrid PCM creeps, and below ~2.5 mph that creep cancels most of the brake. Stock ACC keeps POWERTRAIN_DATA
ACC_STATUS set the whole time, and with it set the PCM stops creeping.

openpilot still owns brake (BRAKE_COMMAND) and gas (interceptor). The PCM reads only our ACC_HUD, sent like stock's
braking frame: PCM_SPEED 0 (no drive torque) and PCM_GAS at stock's per-speed value. Out of openpilot the PCM's ACC
is cancelled as before. With openpilot off (passive) the PCM's cruise state is reported as it is.
"""
import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda.values import CAR, HondaFlags

# stock ACC_HUD PCM_GAS while braking or coasting with PCM_SPEED 0, median by speed, made monotonic
PCM_GAS_BP = [v * CV.MPH_TO_MS for v in (0., 2., 4., 6.5, 10., 18., 22., 27., 35.)]
PCM_GAS_V = [38., 38., 48., 62., 66., 66., 74., 94., 98.]

# Brake floor while openpilot is stopping a stopped car. With creep gone the hold was only what was left of the request
# at the stop. 0.33 is ~102 on the hybrid field through clarity_brake_command, about what stock ACC holds.
STANDSTILL_HOLD_BRAKE = 0.33

# Under this speed a car in the stopping state counts as stopped: openpilot enters stopping below 0.3 m/s, and the
# hybrid can creep at ~0.2 m/s without ever setting the standstill flag.
STOPPED_SPEED = 0.3

# the hold fades in over this time instead of stepping in, which was a lurch at the end of every stop
STANDSTILL_HOLD_RAMP_S = 1.5


def qualified(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> bool:
  return (CP.carFingerprint == CAR.HONDA_CLARITY and CP.openpilotLongitudinalControl and not CP.pcmCruise and
          CP_SP.enableGasInterceptor and not CP.flags & HondaFlags.BOSCH)


class StandstillHold:
  """Latched once the car stops (or creeps under STOPPED_SPEED) while openpilot is stopping; released when openpilot
  leaves the stopping state. carState.standstill flickers at ~2 Hz while stopped, and following it pumped the brake."""
  def __init__(self):
    self.latched = False
    self.floor = 0.0

  def update(self, brake: float, standstill: bool, stopping: bool, v_ego: float, dt: float = DT_CTRL) -> float:
    self.latched = stopping and (self.latched or standstill or abs(v_ego) < STOPPED_SPEED)
    if not self.latched:
      self.floor = 0.0
      return brake
    self.floor = min(STANDSTILL_HOLD_BRAKE, self.floor + STANDSTILL_HOLD_BRAKE * dt / STANDSTILL_HOLD_RAMP_S)
    return max(brake, self.floor)

  def reset(self):
    self.latched = False
    self.floor = 0.0


def hud_gas(v_ego: float) -> int:
  return int(round(float(np.interp(v_ego, PCM_GAS_BP, PCM_GAS_V))))
