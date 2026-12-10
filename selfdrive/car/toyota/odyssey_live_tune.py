#!/usr/bin/env python3
"""Odyssey live-tuning helpers — branch odyssey-lat-delay-learn ONLY.

Base is the stable 0814ODY@1db06ec (NOT odyssey-live-tune v1).
This branch contains v1's logging + presets AND the delay learner
together, so the EON only ever installs this one branch.

Two features, one file:

1. LIVE PRESETS (from v1) — /data/odyssey_lat_preset
   0 = A current : kp 0.28 flat, ki 0.08, steerRateCost 1.0
   1 = B smoother: kp 0.28 -> 0.22 -> 0.16 as speed rises, ki 0.05,
                   steerRateCost 2.5
   2 = C smoothest: kp 0.22 -> 0.17 -> 0.12, ki 0.04, steerRateCost 3.5
   kf stays 0.00003 in all presets. Gains are clamped
   (kp 0.05..0.35, ki 0..0.10, steerRateCost 0.5..5.0); a bad /
   missing preset file means preset 0; gains apply only while
   disengaged.

   CYCLE MODE (2026-12-09, driver request): write "cycle" (or 3)
   to the preset file and the preset advances A -> B -> C -> A by
   itself every time the driver disengages after an engaged stretch
   of at least 3 s, so the next engage uses the next preset — no
   stopping, no SSH, no passenger with a laptop. The current cycle
   position is kept in /data/odyssey_lat_preset_state (missing = A;
   write 0 there to restart the cycle at A). Writing 0/1/2 to the
   preset file turns cycle mode off and fixes that preset. The CSV
   preset column always shows the preset actually in use.

2. ONLINE STEER-DELAY LEARNING — port of upstream openpilot
   0.9.9 "Steering actuation delay is now learned online" /
   0.10.0 "Enable live-learned steering actuation delay"
   (commaai PR #34531 / #34975, selfdrive/locationd/lagd.py,
   LateralLagEstimator). Upstream cross-correlates desired
   curvature (lateral accel) with actual yaw rate from the IMU,
   in a separate lagd daemon, and feeds the learned lag to the
   torque controller as a delay-compensated setpoint.

   This old branch has no lagd daemon, no liveDelay message and
   no torque controller — it has a PID angle controller — so the
   method is adapted, not copied:
   * signals: desired steering angle vs ACTUAL steering angle
     (both already in LatControlPID.update, 100 Hz). The delay
     between them is exactly what makes the PID overshoot.
     Correlation is mean-removed, so a biased steerRatio /
     angleOffset does not fake a delay.
   * estimator: same idea as upstream — sliding window,
     normalized cross-correlation over candidate lags,
     parabolic peak interpolation, confidence from the width
     of the high-correlation run, block averaging, clamps.
     Implemented in pure Python (no FFT / skimage — the EON
     window is 30 s at 20 Hz, 11 candidate lags, ~5k multiply-
     adds per 1 s estimate, trivial).
   * window 30 s, need 25 s of valid data; valid only when
     engaged, vEgo > 13 m/s, driver not touching the wheel,
     not saturated. Lags 0.00..0.50 s, step 0.05 s.
   * learned delay is persisted to /data/odyssey_lat_delay.json
     (versioned, restored only if sane) and logged to the CSV.

   STAGES (do not skip):
   Stage 1 — offline synthetic test (done before push, see the
     test in the branch README / test script).
   Stage 2 — LOG-ONLY on the car (default mode "learn"):
     the learner runs and logs, but the PID setpoint is NOT
     changed. Drive a highway segment, send the CSV, check the
     learned delay is stable and plausible.
   Stage 3 — A/B compensation: only after stage 2 proves the
     estimate, set mode "use" (see read_delay_mode) and compare
     the same highway segment with compensation on vs off.

   Mode file /data/odyssey_lat_delay_mode (missing = "learn"):
     learn  — learn + log only (default, stage 2)
     use    — learn + use the learned delay to delay-compensate
              the PID setpoint (stage 3 only)
     off    — no learning, no compensation (pure v1 behaviour)
     0.25   — a number 0.05..0.50: fixed delay compensation,
              no learning (manual A/B test)
"""
import json
import math
import os
from collections import deque

PRESET_PATH = "/data/odyssey_lat_preset"
PRESET_STATE_PATH = "/data/odyssey_lat_preset_state"
LOG_PATH = "/data/odyssey_lat_live.csv"
LOG_MAX_BYTES = 10 * 1024 * 1024

DELAY_MODE_PATH = "/data/odyssey_lat_delay_mode"
DELAY_STATE_PATH = "/data/odyssey_lat_delay.json"
DELAY_VERSION = 1

# kpBP is in m/s: 0, 13 m/s (~29 mph), 29 m/s (~65 mph)
PRESETS = {
  0: {"name": "A-current", "kpBP": [0.0], "kpV": [0.28],
      "kiBP": [0.0], "kiV": [0.08], "kf": 0.00003, "steerRateCost": 1.0},
  1: {"name": "B-smoother", "kpBP": [0.0, 13.0, 29.0], "kpV": [0.28, 0.22, 0.16],
      "kiBP": [0.0], "kiV": [0.05], "kf": 0.00003, "steerRateCost": 2.5},
  2: {"name": "C-smoothest", "kpBP": [0.0, 13.0, 29.0], "kpV": [0.22, 0.17, 0.12],
      "kiBP": [0.0], "kiV": [0.04], "kf": 0.00003, "steerRateCost": 3.5},
}

LOG_HEADER = ("t,v_mph,active,preset,steer_des_deg,steer_deg,angle_err_deg,"
              "pid_p,pid_i,pid_f,pid_out,curvature,steer_ratio,"
              "stiffness,angle_offset_deg,steer_torque,"
              "delay_s,delay_corr,delay_conf,delay_blocks,delay_status,"
              "delay_used_s,delay_valid_frac,delay_raw_corr,"
              "delay_raw_lag_s,steer_pressed,driver_torque\n")


def _clamp(x, lo, hi):
  try:
    return max(lo, min(hi, float(x)))
  except (TypeError, ValueError):
    return lo


def _preset_file_text():
  try:
    with open(PRESET_PATH, "r") as f:
      return f.read().strip().split()[0].lower()
  except (OSError, ValueError, IndexError):
    return ""


def preset_cycle_enabled():
  """True when the preset file says "cycle" (or 3). Never raises."""
  return _preset_file_text() in ("cycle", "3")


def _read_cycle_state():
  try:
    with open(PRESET_STATE_PATH, "r") as f:
      pid = int(f.read().strip().split()[0])
  except (OSError, ValueError, IndexError):
    pid = 0
  return pid if pid in PRESETS else 0


def advance_preset_cycle():
  """Move the cycle A -> B -> C -> A and persist it. Returns new id.

  Called only on a disengage transition (see latcontrol_pid), so the
  gains never change mid-engagement. Never raises.
  """
  pid = (_read_cycle_state() + 1) % len(PRESETS)
  try:
    with open(PRESET_STATE_PATH, "w") as f:
      f.write(str(pid))
  except OSError:
    pass
  return pid


def read_preset():
  """Return (preset_id, preset_dict). Never raises; defaults to preset 0.

  In cycle mode the id comes from the cycle state file, so every
  reader (PID gains and planner steerRateCost alike) agrees on the
  preset actually in use.
  """
  text = _preset_file_text()
  if text in ("cycle", "3"):
    pid = _read_cycle_state()
  else:
    try:
      pid = int(text)
    except ValueError:
      pid = 0
    if pid not in PRESETS:
      pid = 0
  return pid, PRESETS[pid]


def clamped_preset(pid):
  """Preset dict with every gain clamped to its safe range."""
  p = dict(PRESETS.get(pid, PRESETS[0]))
  p["kpV"] = [_clamp(v, 0.05, 0.35) for v in p["kpV"]]
  p["kiV"] = [_clamp(v, 0.0, 0.10) for v in p["kiV"]]
  p["kf"] = _clamp(p["kf"], 0.0, 0.0002)
  p["steerRateCost"] = _clamp(p["steerRateCost"], 0.5, 5.0)
  return p


def log_lat_row(row):
  """Append one CSV row. Never raises — logging must never break control."""
  try:
    if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
      os.rename(LOG_PATH, LOG_PATH + ".old")
    new_file = not os.path.exists(LOG_PATH)
    with open(LOG_PATH, "a") as f:
      if new_file:
        f.write(LOG_HEADER)
      f.write(row + "\n")
  except OSError:
    pass


# ---------------------------------------------------------------- delay mode
def read_delay_mode():
  """Return (mode, fixed_delay_or_None).

  mode is "learn" (default), "use", "off", or "fixed".
  Never raises.
  """
  try:
    with open(DELAY_MODE_PATH, "r") as f:
      s = f.read().strip().split()[0].lower()
  except (OSError, ValueError, IndexError):
    return "learn", None
  if s in ("learn", "use", "off"):
    return s, None
  try:
    v = float(s)
  except ValueError:
    return "learn", None
  if 0.05 <= v <= 0.50:
    return "fixed", v
  return "learn", None


# ------------------------------------------------------- delay learner
class OdysseyDelayLearner:
  """Online steer-delay estimator (see module docstring).

  Pure-Python normalized cross-correlation of desired vs actual
  steering angle, 20 Hz sampling, 30 s window, 11 candidate lags
  0.00..0.50 s. Block-averaged like upstream lagd (10 estimates
  per block, >=3 blocks to be "estimated").
  """

  DT = 0.05          # 20 Hz sampling
  WINDOW = 600       # 30 s ring buffer
  NEED_SAMPLES = 500  # 25 s of valid data before estimating
  LAGS = [i * 0.05 for i in range(11)]  # 0.00..0.50 s
  MIN_LAG = 0.05
  MAX_LAG = 0.50
  # Correlate the ANGLE RATE (first difference), not the angle itself:
  # desired angle is smooth, so its correlation peak is broad and the
  # confidence test (width of the high-correlation run) rejects it.
  # The rate sharpens the peak — the same reason upstream correlates
  # lateral accel (a rate-like signal) instead of curvature.
  MIN_DIFF_STD_DEG = 0.03  # per 20 Hz sample, ~0.6 deg/s of steering rate
  # v2 (2026-12-07 real-data finding): raw 20 Hz angle-rate correlation
  # on this rig peaks at only ~0.55 median (max 0.75 over a full day),
  # so the original MIN_CORR=0.85 was unreachable and the learner never
  # estimated. Smoothing both rate signals with a 5-sample (0.25 s)
  # moving average first raises the peak to ~0.83-0.88 without shifting
  # it (same filter both sides); gate 0.60 keeps a real margin above
  # noise while staying reachable. Confidence gate lowered likewise:
  # smoothing broadens the peak, so the high-corr run is wider.
  SMOOTH_SAMPLES = 5
  MIN_CORR = 0.60
  MIN_CONFIDENCE = 0.30
  BLOCK_SIZE = 10
  BLOCKS_NEEDED = 3

  def __init__(self, initial_delay=0.10):
    self.initial_delay = _clamp(initial_delay, self.MIN_LAG, self.MAX_LAG)
    self.desired = deque(maxlen=self.WINDOW)
    self.actual = deque(maxlen=self.WINDOW)
    self.valid = deque(maxlen=self.WINDOW)
    self._since_estimate = 0
    self._block_sum = 0.0
    self._block_n = 0
    self.block_means = []  # completed block means, max 50
    self.delay = self.initial_delay
    self.corr = 0.0
    self.confidence = 0.0
    self.status = 0  # 0 = learning, 1 = estimated
    # v2 diagnostics, updated on EVERY estimate attempt (accepted or
    # not) and logged to CSV, so a drive that learns nothing still
    # shows which gate rejected it. v1 only set corr/conf on success,
    # which made a full day of rejections look like all-zero columns.
    self.last_valid_frac = 0.0
    self.last_raw_corr = 0.0
    self.last_raw_lag = 0.0
    self._load_state()

  # -- persistence ---------------------------------------------------
  def _load_state(self):
    try:
      with open(DELAY_STATE_PATH, "r") as f:
        st = json.load(f)
      if st.get("version") != DELAY_VERSION:
        return
      d = float(st["delay"])
      blocks = st.get("blocks", [])
      if not (self.MIN_LAG <= d <= self.MAX_LAG):
        return
      if len(blocks) >= self.BLOCKS_NEEDED:
        import statistics
        if statistics.pstdev(blocks) > 0.05:
          return
        self.block_means = [float(b) for b in blocks[-50:]]
        self.delay = d
        self.status = 1
    except Exception:
      pass

  def _save_state(self):
    try:
      with open(DELAY_STATE_PATH, "w") as f:
        json.dump({"version": DELAY_VERSION, "delay": round(self.delay, 3),
                   "std": round(self.std, 3) if self.std is not None else None,
                   "blocks": [round(b, 3) for b in self.block_means]}, f)
    except OSError:
      pass

  @property
  def std(self):
    if len(self.block_means) < 2:
      return None
    import statistics
    return statistics.pstdev(self.block_means)

  @property
  def effective_delay(self):
    """Delay to use for compensation: learned if estimated, else initial."""
    return self.delay if self.status == 1 else self.initial_delay

  # -- sampling ------------------------------------------------------
  def update(self, desired_deg, actual_deg, valid):
    self.desired.append(float(desired_deg))
    self.actual.append(float(actual_deg))
    self.valid.append(bool(valid))
    self._since_estimate += 1
    if self._since_estimate >= 20:  # estimate at most once a second
      self._since_estimate = 0
      self._try_estimate()

  # -- estimation ----------------------------------------------------
  def _try_estimate(self):
    if len(self.desired) < self.NEED_SAMPLES:
      return
    self.last_valid_frac = sum(self.valid) / float(len(self.valid))
    if self.last_valid_frac < 0.8:
      return
    lag, corr, conf = self._estimate_lag()
    # diagnostics reflect the latest attempt either way
    self.corr = corr
    self.confidence = conf
    if lag is None:
      return
    self._block_sum += lag
    self._block_n += 1
    if self._block_n >= self.BLOCK_SIZE:
      mean = self._block_sum / self._block_n
      self._block_sum = 0.0
      self._block_n = 0
      self.block_means.append(mean)
      if len(self.block_means) > 50:
        self.block_means.pop(0)
      if len(self.block_means) >= self.BLOCKS_NEEDED:
        import statistics
        m = statistics.mean(self.block_means)
        s = statistics.pstdev(self.block_means)
        if s <= 0.05:
          self.delay = _clamp(m, self.MIN_LAG, self.MAX_LAG)
          self.status = 1
          self._save_state()
        else:
          self.status = 0

  def _estimate_lag(self):
    """Return (lag_s, corr, confidence) or (None, 0, 0)."""
    des = list(self.desired)
    act = list(self.actual)
    val = list(self.valid)
    n = len(des)
    if n < 100:
      return None, 0.0, 0.0
    # first differences (angle rate), valid only across two valid samples
    ddes = [des[i] - des[i - 1] for i in range(1, n)]
    dact = [act[i] - act[i - 1] for i in range(1, n)]
    dval = [val[i] and val[i - 1] for i in range(1, n)]
    # v2: smooth both rate signals (same filter, peak does not shift)
    ddes = self._smooth(ddes)
    dact = self._smooth(dact)
    m = len(ddes)
    vd = [ddes[i] for i in range(m) if dval[i]]
    va = [dact[i] for i in range(m) if dval[i]]
    if len(vd) < 100:
      return None, 0.0, 0.0
    md = sum(vd) / len(vd)
    ma = sum(va) / len(va)
    sd = math.sqrt(sum((x - md) ** 2 for x in vd) / len(vd))
    sa = math.sqrt(sum((x - ma) ** 2 for x in va) / len(va))
    if sd < self.MIN_DIFF_STD_DEG or sa < self.MIN_DIFF_STD_DEG:
      return None, 0.0, 0.0

    corrs = []
    for lag_s in self.LAGS:
      lag = int(round(lag_s / self.DT))
      pairs_d = []
      pairs_a = []
      for i in range(m - lag):
        if dval[i] and dval[i + lag]:
          pairs_d.append(ddes[i] - md)
          pairs_a.append(dact[i + lag] - ma)
      if len(pairs_d) < 400:
        corrs.append(-1.0)
        continue
      num = sum(a * b for a, b in zip(pairs_d, pairs_a))
      den = math.sqrt(sum(a * a for a in pairs_d) * sum(b * b for b in pairs_a))
      corrs.append(num / den if den > 0 else -1.0)

    peak = max(range(len(corrs)), key=lambda i: corrs[i])
    corr = corrs[peak]
    self.last_raw_corr = corr
    self.last_raw_lag = self.LAGS[peak]
    if corr < self.MIN_CORR:
      return None, corr, 0.0
    # v2 edge guard: a peak at lag 0.00 or 0.50 means the true delay
    # is outside the search range (or there is no real peak). With
    # smoothing + the lower corr gate, a true 0.80 s delay otherwise
    # passes at the 0.50 edge and would claim a false 0.50 s estimate
    # (caught by the synthetic test). Interior peaks only.
    if peak == 0 or peak == len(corrs) - 1:
      return None, corr, 0.0
    # parabolic peak interpolation (sub-sample, like upstream)
    lag = self.LAGS[peak]
    if 0 < peak < len(corrs) - 1:
      y0, y1, y2 = corrs[peak - 1], corrs[peak], corrs[peak + 1]
      denom = (y0 - 2 * y1 + y2)
      if denom != 0:
        lag += 0.5 * (y0 - y2) / denom * 0.05
    lag = _clamp(lag, self.MIN_LAG, self.MAX_LAG)
    # confidence: width of the high-correlation run around the peak
    thresh = 0.9 * corr
    lo = peak
    while lo > 0 and corrs[lo - 1] >= thresh:
      lo -= 1
    hi = peak
    while hi < len(corrs) - 1 and corrs[hi + 1] >= thresh:
      hi += 1
    width_s = (hi - lo + 1) * 0.05
    confidence = max(0.0, min(1.0, 1.0 - width_s))
    if confidence < self.MIN_CONFIDENCE:
      return None, corr, confidence
    return lag, corr, confidence

  def _smooth(self, x):
    """Centered moving average, SMOOTH_SAMPLES wide. Same filter on
    desired and actual, so the correlation peak does not shift."""
    w = self.SMOOTH_SAMPLES
    if w <= 1 or len(x) < w:
      return list(x)
    half = w // 2
    out = []
    run = sum(x[:w])
    for i in range(len(x)):
      lo = i - half
      hi = i + half
      if lo < 0 or hi >= len(x):
        seg = x[max(0, lo):hi + 1]
        out.append(sum(seg) / len(seg))
      else:
        if i > half:
          run += x[hi] - x[lo - 1]
        out.append(run / w)
    return out
