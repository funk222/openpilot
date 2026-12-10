# odyssey-lat-delay-learn — Odyssey: logging + presets + online steer-delay learning

## v2 learner fix (2026-12-07, after first real drive)
Stage 2 drive (2 segments, ~50 min, max 44 mph) produced a 3.3 MB
CSV but the learner never estimated: delay columns all zero, no
`/data/odyssey_lat_delay.json`. Root cause: MIN_CORR=0.85 on raw
20 Hz steering-rate diffs is unreachable on this rig (offline raw
peak corr median ~0.55, max 0.75). v2 changes, log-only behaviour
unchanged:
- Smooth both rate signals (5-sample / 0.25 s moving average, same
  filter both sides so the peak does not shift) before correlating;
  smoothed peak corr on the real data is ~0.83-0.88.
- MIN_CORR 0.85 -> 0.60, MIN_CONFIDENCE 0.5 -> 0.30.
- Edge guard: peak at lag 0.00 or 0.50 is rejected (true delay
  outside the search range must not claim the edge value; synthetic
  test caught a true 0.80 s claiming 0.50 s without this).
- Diagnostics in CSV on every attempt: delay_valid_frac,
  delay_raw_corr, delay_raw_lag_s, steer_pressed, driver_torque
  (27 columns total; viewer unchanged, reads first 22).
- Offline replay of the 2026-12-07 CSV through the v2 learner
  estimates delay 0.116 / 0.112 s (status=1, 38 blocks each segment)
  — only slightly above the static 0.10 s, so delay compensation
  alone is expected to be a small gain. Highway (55-65 mph) data
  is still needed; preset B/C A/B on the highway is likely the
  bigger lever for the sway.

Branch of the stable main `0814ODY@1db06ec`. `0814ODY` is untouched.
`odyssey-live-tune` v1 (0fb2928) is NOT installed — this branch
contains v1's logging + presets AND the delay learner together,
so the EON installs this one branch only.

## Problem
Odyssey steering is jerky on the highway: sudden large corrections,
car sways back and forth. Two suspects from the 0814ODY code:
(1) lateral PID kp=0.28 single-point, no speed scheduling;
(2) steerActuatorDelay is a fixed 0.10 s — if the real EPS delay
is larger, the PID over-corrects and oscillates.

## What this branch adds (Python only — no C++ rebuild needed)
1. **Live presets** — `selfdrive/car/toyota/odyssey_live_tune.py`
   - 0 = A current: kp 0.28 flat, ki 0.08, steerRateCost 1.0
   - 1 = B smoother: kp 0.28 / 0.22 / 0.16 at 0 / 29 / 65 mph, ki 0.05, steerRateCost 2.5
   - 2 = C smoothest: kp 0.22 / 0.17 / 0.12, ki 0.04, steerRateCost 3.5
   - kf stays 0.00003. Gains clamped, apply only while disengaged.
   - Switch: `echo 1 > /data/odyssey_lat_preset`, disengage, re-engage.
   - Cycle mode: `echo cycle > /data/odyssey_lat_preset` — preset
     advances A→B→C→A automatically on each disengage after ≥3 s
     engaged, so the next engage uses the next preset. State in
     `/data/odyssey_lat_preset_state` (missing = A). Writing 0/1/2
     fixes a preset and turns cycle off.
2. **Online steer-delay learning** — port of upstream openpilot
   0.9.9 / 0.10.0 (`lagd.py`, LateralLagEstimator, PR #34531/#34975).
   Upstream cross-correlates desired curvature with IMU yaw rate
   in a separate daemon and feeds the lag to the torque controller.
   This old branch has no lagd / liveDelay / torque controller, so
   the method is adapted: cross-correlate **desired steering
   angle vs actual steering angle** (both in LatControlPID, 100 Hz,
   downsampled to 20 Hz). Same idea otherwise: 30 s window, need
   25 s valid, lags 0.00–0.50 s step 0.05 s, normalized
   cross-correlation, parabolic peak interpolation, confidence
   from the high-correlation run width, block averaging
   (10 estimates/block, ≥3 blocks, block std ≤0.05 s to be
   "estimated"). Pure Python, no FFT/skimage.
   Learned delay is persisted to `/data/odyssey_lat_delay.json`
   and logged to the CSV (delay_s, delay_corr, delay_conf,
   delay_blocks, delay_status, delay_used_s).
3. **10 Hz CSV log** — `/data/odyssey_lat_live.csv`: time, mph,
   active, preset, desired/actual angle, angle error, PID p/i/f/
   output, curvature, live steerRatio/stiffness/angleOffset,
   torque, plus the delay columns above. Rotates at 10 MB.
4. **SSH live viewer** — `tools/odyssey_lat_view.py`:
   `python3 /data/openpilot/tools/odyssey_lat_view.py` (1 Hz line,
   now also shows the delay estimate).

## Install on the EON (do NOT install odyssey-live-tune v1)
SSH into the EON (phone hotspot, or comma Athena SSH), then:
```
cd /data/openpilot
git fetch origin
git checkout odyssey-lat-delay-learn
git log --oneline -1   # expect the delay-learn commit (parent 1db06ec)
# Python-only change: restart openpilot (or reboot the EON)
```
No factory reset, no panda reflash. To go back:
`git checkout 0814ODY` and restart.

## Verification — 3 stages, do not skip
**Stage 1 — offline synthetic test (done before push, ALL PASS):**
`tools/test_odyssey_delay_learner.py` — 27 checks, exit 0.
`py_compile` passes on all 5 Python files. Known delays are
recovered exactly: 0.25→0.250, 0.15→0.150, 0.05→0.050,
0.30→0.300, 0.40→0.400 s (corr 0.92–0.93). No steering
excitation → no estimate (stays 0.10 s). A true delay of 0.80 s,
outside the 0.00–0.50 s search range, does NOT produce a false
edge estimate — it honestly stays at 0.10 s. Out-of-range
initial delays clamp (2.0→0.50, −1→0.05 s). Missing preset/mode
files fall back to preset 0 / learn-only mode, and a log write
to a missing /data never raises — a bad file can never break
control. Mode/preset parsing is tested for "use", "off", "0.25",
"bad", "99", "" and "1"/"2"/"99"/"bad".

**Stage 2 — LOG-ONLY on the car (default):**
Mode file `/data/odyssey_lat_delay_mode` is missing by default,
which means "learn": the learner runs and logs, but the PID
setpoint is NOT changed — the car drives exactly like v1 preset A
(or B/C if you switch presets). Drive a highway segment at
>29 mph with openpilot engaged, then copy
`/data/odyssey_lat_live.csv` off the EON and send it for analysis.
What to check: delay_s settles to a stable value (delay_status=1,
delay_corr ≥0.85, blocks growing), and whether it is far from
0.10 s. If the true delay is ~0.10 s, delay compensation will
not help much — that is a real result, not a failure.

**Stage 3 — A/B compensation (only after stage 2 proves it):**
```
echo use > /data/odyssey_lat_delay_mode
```
then disengage + re-engage. The PID now compares the actual
angle with the desired angle from delay_s seconds ago, instead
of fighting the actuator lag. Drive the SAME highway segment
and compare the sway with stage 2. To turn it off again:
`echo learn > /data/odyssey_lat_delay_mode` (or `off` to stop
learning entirely, or a number like `echo 0.25 > ...` for a
fixed-delay manual test), then disengage + re-engage.
Mode changes apply only while disengaged.

## Safety
- Presets are bounded and Odyssey-only; preset 0 = the exact
  0814ODY tune. A missing/invalid preset file means preset 0.
- Delay is clamped to 0.05–0.50 s, learned only when engaged,
  fast, hands-off, with strong correlation; a bad estimate is
  never used (status stays 0, delay_used_s stays 0.00 in learn mode).
- If anything feels wrong: disengage, `echo 0 > /data/odyssey_lat_preset`,
  `echo off > /data/odyssey_lat_delay_mode`, re-engage — or
  `git checkout 0814ODY` and restart.
- Effectiveness is NOT guaranteed: it depends on how far the
  true delay is from 0.10 s. Stage 2 tells us that number.
