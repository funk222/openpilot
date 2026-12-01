# odyssey-live-tune — Odyssey steering smoothness, live-tuning branch

Branch of `0814ODY@1db06ec`. `0814ODY` is untouched. Odyssey only;
the E350 tune is not changed (the live-preset guard only applies
when the startup lateral kp is ~0.28).

## Problem
Odyssey steering is jerky on the highway: sudden large corrections,
car sways back and forth. On `0814ODY` the lateral PID is
kp=0.28 / ki=0.08 / kf=0.00003, single-point (kpBP=[0]), so the
same gain is used at 30 mph and at 70 mph. `steerRateCost=1.0`.

## What this branch adds (Python only — no C++ rebuild needed)
1. **Live presets** — `selfdrive/car/toyota/odyssey_live_tune.py`
   - 0 = A current: kp 0.28 flat, ki 0.08, steerRateCost 1.0
   - 1 = B smoother: kp 0.28 / 0.22 / 0.16 at 0 / 29 / 65 mph, ki 0.05, steerRateCost 2.5
   - 2 = C smoothest: kp 0.22 / 0.17 / 0.12, ki 0.04, steerRateCost 3.5
   - kf stays 0.00003 in all presets. Gains are clamped
     (kp 0.05–0.35, ki 0–0.10, steerRateCost 0.5–5.0).
2. **Preset switching without reflash** — write the preset number
   to `/data/odyssey_lat_preset`, then disengage and re-engage.
   Gains change ONLY while disengaged, never mid-engagement.
   `LatControlPID` re-reads the file when disengaged;
   `LateralPlanner` re-reads steerRateCost once a second.
3. **10 Hz CSV log** — `/data/odyssey_lat_live.csv`:
   time, mph, active, preset, desired / actual steering angle,
   angle error, PID p/i/f/output, curvature, live steerRatio,
   stiffnessFactor, angleOffset, steering torque. Rotates at 10 MB.
   Logging is wrapped in try/except and can never break control.
4. **SSH live viewer** — `tools/odyssey_lat_view.py`:
   `python3 /data/openpilot/tools/odyssey_lat_view.py`
   prints a 1 Hz readable line from the CSV.

## Install on the EON
SSH into the EON (phone hotspot, or comma Athena SSH), then:
```
cd /data/openpilot
git fetch origin
git checkout odyssey-live-tune
# Python-only change: restart openpilot (or reboot the EON)
# and confirm the branch in Settings / About, or:
git log --oneline -1   # expect the odyssey-live-tune v1 commit
```
No factory reset, no panda reflash. To go back:
`git checkout 0814ODY` and restart.

## Live session (voice + all three methods)
- **Screen / voice (A):** there is no C++ HUD change in v1 yet.
  Use the SSH viewer on a laptop in the car (method C) and read
  its 1 Hz line aloud, or drive, then send the CSV (method B).
  A HUD overlay is the planned v2, once v1 proves the presets
  change behaviour as expected.
- **Preset switching (while driving):** passenger (or SSH) runs
  `echo 1 > /data/odyssey_lat_preset`, driver disengages on a
  straight stretch, re-engages, and reports how the sway feels.
  One preset per highway segment; do not change presets in a curve.
- **After the drive (B):** copy `/data/odyssey_lat_live.csv`
  off the EON (`scp`, or Athena `listDataDirectory`) and send it
  for analysis. The columns that matter most: angle error,
  PID p, live steerRatio / stiffness — if p spikes first, it is
  gain; if steerRatio drifts during the drive, it is the learner.

## Safety
- Presets are bounded and Odyssey-only; preset 0 = the exact
  0814ODY tune. A missing/invalid preset file means preset 0.
- If anything feels wrong: disengage, `echo 0 > /data/odyssey_lat_preset`,
  re-engage — or `git checkout 0814ODY` and restart.
- Do not edit the preset file while engaged and expect an
  instant change: it deliberately waits for the next engagement.
