import math

from selfdrive.controls.lib.pid import PIController
from selfdrive.controls.lib.drive_helpers import get_steer_max
from selfdrive.controls.lib.latcontrol import LatControl, MIN_STEER_SPEED
from cereal import log

# odyssey-live-tune ONLY: runtime preset + 10 Hz CSV log (see
# selfdrive/car/toyota/odyssey_live_tune.py). Gains change only while
# disengaged, never mid-engagement. Logging never raises.
try:
  from selfdrive.car.toyota.odyssey_live_tune import (
    read_preset, clamped_preset, log_lat_row)
  _LIVE_TUNE = True
except Exception:
  _LIVE_TUNE = False


class LatControlPID(LatControl):
  def __init__(self, CP, CI):
    super().__init__(CP, CI)
    self.pid = PIController((CP.lateralTuning.pid.kpBP, CP.lateralTuning.pid.kpV),
                            (CP.lateralTuning.pid.kiBP, CP.lateralTuning.pid.kiV),
                            k_f=CP.lateralTuning.pid.kf, pos_limit=1.0, neg_limit=-1.0)
    self.get_steer_feedforward = CI.get_steer_feedforward_function()
    # Odyssey guard: only apply live presets on the Odyssey tune
    # (startup kp ~0.28). The E350 tune (kp 0.9) is left alone.
    self._live_tune = _LIVE_TUNE and abs(CP.lateralTuning.pid.kpV[0] - 0.28) < 0.05
    self._preset_id = 0
    self._frame = 0

  def reset(self):
    super().reset()
    self.pid.reset()

  def _apply_preset(self):
    pid, _ = read_preset()
    if pid == self._preset_id:
      return
    p = clamped_preset(pid)
    self.pid._k_p = [list(p["kpBP"]), list(p["kpV"])]
    self.pid._k_i = [list(p["kiBP"]), list(p["kiV"])]
    self.pid.k_f = p["kf"]
    self._preset_id = pid

  def update(self, active, CS, CP, VM, params, last_actuators, desired_curvature, desired_curvature_rate):
    pid_log = log.ControlsState.LateralPIDState.new_message()
    pid_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    pid_log.steeringRateDeg = float(CS.steeringRateDeg)

    angle_steers_des_no_offset = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
    angle_steers_des = angle_steers_des_no_offset + params.angleOffsetDeg

    pid_log.steeringAngleDesiredDeg = angle_steers_des
    pid_log.angleError = angle_steers_des - CS.steeringAngleDeg
    if CS.vEgo < MIN_STEER_SPEED or not active:
      output_steer = 0.0
      pid_log.active = False
      self.pid.reset()
      # Preset changes apply here only — while disengaged.
      # Throttled to ~twice a second via the frame counter below.
      if self._live_tune and self._frame % 50 == 0:
        try:
          self._apply_preset()
        except Exception:
          pass
    else:
      steers_max = get_steer_max(CP, CS.vEgo)
      self.pid.pos_limit = steers_max
      self.pid.neg_limit = -steers_max

      # offset does not contribute to resistive torque
      steer_feedforward = self.get_steer_feedforward(angle_steers_des_no_offset, CS.vEgo)

      deadzone = 0.0

      output_steer = self.pid.update(angle_steers_des, CS.steeringAngleDeg, override=CS.steeringPressed,
                                     feedforward=steer_feedforward, speed=CS.vEgo, deadzone=deadzone)
      pid_log.active = True
      pid_log.p = self.pid.p
      pid_log.i = self.pid.i
      pid_log.f = self.pid.f
      pid_log.output = output_steer
      pid_log.saturated = self._check_saturation(steers_max - abs(output_steer) < 1e-3, CS)

    # 10 Hz live log for post-drive analysis (and the SSH live viewer).
    if self._live_tune:
      self._frame += 1
      if self._frame % 10 == 0:
        try:
          from common.realtime import sec_since_boot
          try:
            tq = int(CS.steeringTorqueEps)
          except Exception:
            tq = 0
          row = ("%.1f,%.1f,%d,%d,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.5f,%.2f,%.2f,%.2f,%d" % (
            sec_since_boot(), CS.vEgo * 2.23694, 1 if active else 0, self._preset_id,
            angle_steers_des, CS.steeringAngleDeg, pid_log.angleError,
            self.pid.p, self.pid.i, self.pid.f, output_steer,
            desired_curvature, params.steerRatio, params.stiffnessFactor,
            params.angleOffsetDeg, tq))
          log_lat_row(row)
        except Exception:
          pass

    return output_steer, angle_steers_des, pid_log
