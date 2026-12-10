import math
from collections import deque

from selfdrive.controls.lib.pid import PIController
from selfdrive.controls.lib.drive_helpers import get_steer_max
from selfdrive.controls.lib.latcontrol import LatControl, MIN_STEER_SPEED
from cereal import log

# odyssey-lat-delay-learn ONLY: runtime presets + 10 Hz CSV log +
# online steer-delay learning (see selfdrive/car/toyota/
# odyssey_live_tune.py). Gains change only while disengaged, never
# mid-engagement. Delay compensation is OFF by default (mode "learn"):
# the learner runs and logs, the PID setpoint is unchanged.
# Logging never raises.
try:
  from selfdrive.car.toyota.odyssey_live_tune import (
    read_preset, clamped_preset, log_lat_row,
    OdysseyDelayLearner, read_delay_mode,
    preset_cycle_enabled, advance_preset_cycle)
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
    # Cycle mode: advance A->B->C->A on disengage (see odyssey_live_tune)
    self._was_active = False
    self._active_frames = 0
    # Delay learner (log-only by default). Initial delay is the car's
    # own static steerActuatorDelay (0.10 s for the Odyssey).
    self._delay_learner = None
    self._delay_mode = "learn"
    self._delay_fixed = None
    self._des_buf = deque(maxlen=60)       # 0.6 s of desired angle, 100 Hz
    self._des_no_off_buf = deque(maxlen=60)
    if self._live_tune:
      try:
        self._delay_learner = OdysseyDelayLearner(
          initial_delay=float(CP.steerActuatorDelay))
      except Exception:
        self._delay_learner = None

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

  def _delay_used(self):
    """Delay (s) actually applied to the PID setpoint this update.

    0.0 in learn/off mode. In use/fixed mode the learned/fixed delay.
    """
    if self._delay_learner is None:
      return 0.0
    if self._delay_mode == "use":
      return self._delay_learner.effective_delay
    if self._delay_mode == "fixed" and self._delay_fixed is not None:
      return self._delay_fixed
    return 0.0

  def update(self, active, CS, CP, VM, params, last_actuators, desired_curvature, desired_curvature_rate):
    pid_log = log.ControlsState.LateralPIDState.new_message()
    pid_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    pid_log.steeringRateDeg = float(CS.steeringRateDeg)

    angle_steers_des_no_offset = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
    angle_steers_des = angle_steers_des_no_offset + params.angleOffsetDeg

    pid_log.steeringAngleDesiredDeg = angle_steers_des
    pid_log.angleError = angle_steers_des - CS.steeringAngleDeg
    delay_used_s = 0.0

    # Cycle mode (preset file = "cycle"): each disengage after an
    # engaged stretch of >=3 s advances A->B->C->A, applied below
    # while disengaged, so the next engage uses the next preset.
    # The 3 s minimum keeps an accidental tap from cycling.
    if self._live_tune:
      if active:
        self._active_frames += 1
      elif self._was_active:
        if self._active_frames >= 300:
          try:
            if preset_cycle_enabled():
              advance_preset_cycle()
          except Exception:
            pass
        self._active_frames = 0
      self._was_active = bool(active)

    # Delay learner sampling at 20 Hz (every 5th update), in time order
    # whether engaged or not, so the lag alignment stays true. Valid
    # only when engaged, fast, driver hands-off.
    if self._live_tune and self._delay_learner is not None:
      self._des_buf.append(angle_steers_des)
      self._des_no_off_buf.append(angle_steers_des_no_offset)
      if self._frame % 5 == 0:
        try:
          valid = bool(active) and CS.vEgo > 13.0 and not CS.steeringPressed
          self._delay_learner.update(angle_steers_des, CS.steeringAngleDeg, valid)
        except Exception:
          pass

    if CS.vEgo < MIN_STEER_SPEED or not active:
      output_steer = 0.0
      pid_log.active = False
      self.pid.reset()
      # Preset and delay-mode changes apply here only — while disengaged.
      # Throttled to ~twice a second via the frame counter below.
      if self._live_tune and self._frame % 50 == 0:
        try:
          self._apply_preset()
        except Exception:
          pass
        try:
          mode, fixed = read_delay_mode()
          self._delay_mode = mode
          self._delay_fixed = fixed
        except Exception:
          pass
    else:
      steers_max = get_steer_max(CP, CS.vEgo)
      self.pid.pos_limit = steers_max
      self.pid.neg_limit = -steers_max

      # Delay compensation (stage 3 only — 0.0 in learn/off mode):
      # compare the actual angle with the desired angle from
      # delay_used seconds ago, i.e. what the car should have
      # achieved by now, instead of fighting the actuator lag.
      delay_used_s = self._delay_used()
      if delay_used_s > 0.0 and len(self._des_buf) > 5:
        n = int(round(delay_used_s / 0.01))
        n = max(0, min(n, len(self._des_buf) - 1))
        setpoint = self._des_buf[-1 - n]
        setpoint_no_offset = self._des_no_off_buf[-1 - n]
      else:
        delay_used_s = 0.0
        setpoint = angle_steers_des
        setpoint_no_offset = angle_steers_des_no_offset

      # offset does not contribute to resistive torque
      steer_feedforward = self.get_steer_feedforward(setpoint_no_offset, CS.vEgo)

      deadzone = 0.0

      output_steer = self.pid.update(setpoint, CS.steeringAngleDeg, override=CS.steeringPressed,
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
          if self._delay_learner is not None:
            dly = self._delay_learner.delay
            dcorr = self._delay_learner.corr
            dconf = self._delay_learner.confidence
            dblocks = len(self._delay_learner.block_means)
            dstatus = self._delay_learner.status
            dvalid = self._delay_learner.last_valid_frac
            draw_corr = self._delay_learner.last_raw_corr
            draw_lag = self._delay_learner.last_raw_lag
          else:
            dly = dcorr = dconf = 0.0
            dblocks = 0
            dstatus = 0
            dvalid = draw_corr = draw_lag = 0.0
          try:
            dtq = int(CS.steeringTorque)
          except Exception:
            dtq = 0
          row = ("%.1f,%.1f,%d,%d,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.5f,%.2f,%.2f,%.2f,%d,%.3f,%.2f,%.2f,%d,%d,%.3f,%.2f,%.2f,%.2f,%d,%d" % (
            sec_since_boot(), CS.vEgo * 2.23694, 1 if active else 0, self._preset_id,
            angle_steers_des, CS.steeringAngleDeg, pid_log.angleError,
            self.pid.p, self.pid.i, self.pid.f, output_steer,
            desired_curvature, params.steerRatio, params.stiffnessFactor,
            params.angleOffsetDeg, tq,
            dly, dcorr, dconf, dblocks, dstatus, delay_used_s,
            dvalid, draw_corr, draw_lag,
            1 if CS.steeringPressed else 0, dtq))
          log_lat_row(row)
        except Exception:
          pass

    return output_steer, angle_steers_des, pid_log
