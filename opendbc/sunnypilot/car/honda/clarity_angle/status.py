"""What the angle EPS reports about itself. Any fault here is a temporary steering fault, and nothing steers while it lasts."""
from opendbc.car.carlog import carlog
from opendbc.sunnypilot.car.honda.clarity_angle.protocol import MODE_ANGLE, SUPPORTED_BUILDS, reason_name

# all in carState updates (100 Hz)
STATUS_TIMEOUT = 50  # EPS_CAL_STATUS is 50 Hz
# Without a new EPS_LINEAR_ANGLE, stop steering after ANGLE_SEND_TIMEOUT and fault after ANGLE_TIMEOUT. Panda blocks targets
# at 50 ms and sees the bus 10-20 ms earlier than carState, so openpilot has to stop first.
ANGLE_SEND_TIMEOUT = 3
ANGLE_TIMEOUT = 5
# A request the EPS does not act on. Measured from request to steering: 14 ms typical, 34 ms at most.
LOOP_START_TIMEOUT = 10
# EPS_LINEAR_ANGLE carries the measured angle before and after the variable-ratio map. They must roughly agree; a sign error
# shows up beyond ~6 deg.
MISMATCH_TIMEOUT = 10
MISMATCH_ABS = 10.  # deg
MISMATCH_REL = 0.25


class EpsStatus:
  """EPS_CAL_STATUS: is this a supported build, running its angle mode, without a fault?"""
  def __init__(self):
    self.fault = "no_status"
    self.build_id = 0
    self.seen = False
    self.last_ts = 0
    self.frames_since = 0
    self.requested = False
    self.not_running_frames = 0

  def note_request(self, requested: bool) -> None:
    """CarController: did this frame ask the EPS to steer?"""
    self.requested = requested

  def update(self, cp) -> str:
    fault = self._update(cp)
    if fault != self.fault:
      carlog.warning(f"Clarity angle EPS status: {fault or 'ok'}, build {self.build_id:#04x}")
      self.fault = fault
    return fault

  def _update(self, cp) -> str:
    ts = cp.ts_nanos["EPS_CAL_STATUS"]["COUNTER"]
    if ts != self.last_ts:
      self.last_ts, self.frames_since, self.seen = ts, 0, True
    else:
      self.frames_since += 1

    if not self.seen:
      return "no_status"
    if self.frames_since > STATUS_TIMEOUT:
      return "lost"

    status = cp.vl["EPS_CAL_STATUS"]
    self.build_id = int(status["BUILD_ID"])
    if not status["LAYOUT_4"] or self.build_id not in SUPPORTED_BUILDS:
      return "unsupported_build"
    if status["ACTIVE_MODE"] != MODE_ANGLE:
      return "inactive_mode"  # it switches at the next LKAS idle, which this fault brings about

    # The EPS keeps STEERING set through a driver override. Without this check, a request it never acts on would be silent.
    self.not_running_frames = self.not_running_frames + 1 if self.requested and not status["STEERING"] else 0
    if status["FAULT"]:
      return f"angle_fault {reason_name(int(status['REASON']))}"
    if self.not_running_frames > LOOP_START_TIMEOUT:
      return f"not_steering {reason_name(int(status['REASON']))}"
    return ""


class LinearAngle:
  """EPS_LINEAR_ANGLE: the measured angle openpilot and panda steer against"""
  def __init__(self):
    self.fault = "no_angle"
    self.angle = 0.  # deg
    self.seen = False
    self.aligned = False
    self.last_ts = 0
    self.frames_since = 0
    self.mismatch_frames = 0

  @property
  def ready(self) -> bool:
    return self.fault == "" and self.frames_since <= ANGLE_SEND_TIMEOUT

  def update(self, cp) -> str:
    self.fault = self._update(cp)
    return self.fault

  def _update(self, cp) -> str:
    msg = cp.vl["EPS_LINEAR_ANGLE"]
    ts = cp.ts_nanos["EPS_LINEAR_ANGLE"]["COUNTER"]
    if ts != self.last_ts:
      self.last_ts, self.frames_since, self.seen = ts, 0, True
      self.angle, published = msg["LINEAR_ANGLE"], msg["PUBLISHED_ANGLE"]
      self.aligned = bool(msg["REF_LATCHED"])
      mismatch = self.aligned and abs(self.angle - published) > MISMATCH_ABS + MISMATCH_REL * abs(published)
      self.mismatch_frames = self.mismatch_frames + 1 if mismatch else 0
    else:
      self.frames_since += 1

    if not self.seen:
      return "no_angle"
    if self.mismatch_frames >= MISMATCH_TIMEOUT:
      return "angle_mismatch"
    if self.frames_since > ANGLE_TIMEOUT:
      return "angle_lost"
    if not self.aligned:
      return "angle_not_aligned"
    return ""
