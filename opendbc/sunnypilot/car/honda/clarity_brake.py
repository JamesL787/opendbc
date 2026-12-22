"""
The Honda Clarity's brake command: the inverse of its measured brake curve, up to 320 on COMPUTER_BRAKE_HYBRID.

Measured on the car (aEgo 0.15 s after the command, openpilot braking alone): regen alone and linear to ~52, a knee
where regen saturates and friction starts, then friction carries the rest. The top knot is that fit extrapolated, to
the stock ACC camera's own ceiling of 320. The brake fraction (after wind_brake) is read as the brake's share of the
decel in m/s2.
"""
import numpy as np

DECEL_BP = [0.0, 0.3, 0.7, 1.0, 1.27, 1.5, 1.7, 1.85, 2.2, 2.55, 2.7, 3.3]
COMMAND_V = [0.0, 8.0, 22.0, 38.0, 52.0, 95.0, 112.0, 130.0, 150.0, 170.0, 200.0, 320.0]
BRAKE_MAX = 320


def clarity_brake_command(brake_fraction: float, v_ego: float) -> int:
  measured = float(np.interp(brake_fraction * 4.8, DECEL_BP, COMMAND_V))
  # The curve was measured at 5-35 mph. Below ~3 mph regen fades out and the brake is all friction, so the linear
  # command (fraction * 256) stays a floor, fading out by ~7 mph.
  linear_floor = brake_fraction * 256.0 * float(np.interp(v_ego, [1.3, 3.0], [1.0, 0.0]))
  return int(np.clip(max(measured, linear_floor), 0, BRAKE_MAX))
