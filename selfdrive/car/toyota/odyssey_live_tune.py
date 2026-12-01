#!/usr/bin/env python3
"""Odyssey live-tuning helpers — branch odyssey-live-tune ONLY.

Odyssey steering was jerky / oscillating on the highway on 0814ODY
(kp=0.28 single-point, no speed scheduling). This module lets the
driver try smoother presets WITHOUT rebuilding or reflashing:

  echo 1 > /data/odyssey_lat_preset     # SSH into the EON, then
  # disengage and re-engage on a straight stretch; the new gains
  # apply on the next engagement only, never mid-engagement.
  echo 0 > /data/odyssey_lat_preset     # back to the 0814ODY tune

Presets (Odyssey only — the E350 tune kp=0.9 is left alone):
  0  A current : kp 0.28 flat, ki 0.08, steerRateCost 1.0
  1  B smoother: kp 0.28 -> 0.22 -> 0.16 as speed rises, ki 0.05,
                 steerRateCost 2.5
  2  C smoothest: kp 0.22 -> 0.17 -> 0.12, ki 0.04, steerRateCost 3.5
     kf stays 0.00003 in all presets (the PID_A feedforward).

Safety rules, enforced here, not by convention:
  * gains are clamped (kp 0.05..0.35, ki 0..0.10, steerRateCost 0.5..5.0);
  * a bad / missing / out-of-range preset file means preset 0;
  * callers must only apply a new preset while disengaged.
"""
import os

PRESET_PATH = "/data/odyssey_lat_preset"
LOG_PATH = "/data/odyssey_lat_live.csv"
LOG_MAX_BYTES = 10 * 1024 * 1024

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
              "stiffness,angle_offset_deg,steer_torque\n")


def _clamp(x, lo, hi):
  try:
    return max(lo, min(hi, float(x)))
  except (TypeError, ValueError):
    return lo


def read_preset():
  """Return (preset_id, preset_dict). Never raises; defaults to preset 0."""
  try:
    with open(PRESET_PATH, "r") as f:
      pid = int(f.read().strip().split()[0])
  except (OSError, ValueError, IndexError):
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
