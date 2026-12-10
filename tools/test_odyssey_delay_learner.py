#!/usr/bin/env python3
"""Offline synthetic test for OdysseyDelayLearner (stage 1).

Run on a computer (NOT on the EON while driving):
  python3 tools/test_odyssey_delay_learner.py

Feeds the estimator a synthetic desired steering angle and an
actual angle delayed by a KNOWN amount, and checks it recovers
that delay. Also checks the safety fallbacks the car relies on:
out-of-range delays are clamped, and missing/corrupt mode and
preset files fall back to preset 0 / learn-only mode (0.10 s)
without raising — so a bad file can never break control.
No openpilot imports beyond the learner module.
Exit code 0 = all checks passed.
"""
import math
import os
import random
import sys
import tempfile


def load_module():
  try:
    import selfdrive.car.toyota.odyssey_live_tune as mod
    return mod
  except Exception:
    pass
  try:
    import odyssey_live_tune as mod
    return mod
  except Exception:
    pass
  import importlib.util
  here = os.path.dirname(os.path.abspath(__file__))
  path = os.path.join(here, "..", "selfdrive", "car", "toyota", "odyssey_live_tune.py")
  spec = importlib.util.spec_from_file_location("odyssey_live_tune", path)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def run_case(Learner, true_delay, seconds=180, seed=1, noise=0.05):
  rnd = random.Random(seed)
  learner = Learner(initial_delay=0.10)
  # rich excitation: sum of sines, ~4 deg amplitude
  def desired(t):
    return (3.0 * math.sin(2 * math.pi * 0.20 * t)
            + 2.0 * math.sin(2 * math.pi * 0.07 * t + 1.0)
            + 1.0 * math.sin(2 * math.pi * 0.45 * t + 2.0))
  dt = 0.05
  n = int(seconds / dt)
  for i in range(n):
    t = i * dt
    d = desired(t)
    a = desired(t - true_delay) + rnd.gauss(0, noise)
    learner.update(d, a, True)
  return learner


def check(name, cond, detail=""):
  print("%s %s %s" % ("PASS" if cond else "FAIL", name, detail))
  return bool(cond)


def main():
  mod = load_module()
  Learner = mod.OdysseyDelayLearner
  ok = True

  # 1. known delays are recovered within 0.05 s
  for true_delay in (0.25, 0.15, 0.05, 0.30, 0.40):
    learner = run_case(Learner, true_delay)
    ok &= check("recover %.2fs" % true_delay,
                learner.status == 1 and abs(learner.delay - true_delay) <= 0.05,
                "-> learned %.3fs status=%d corr=%.2f conf=%.2f blocks=%d" % (
                  learner.delay, learner.status, learner.corr,
                  learner.confidence, len(learner.block_means)))

  # 2. out-of-range delays never produce a false estimate:
  #    a true delay of 0.80 s is outside the 0.00..0.50 s search
  #    range, so correlation never reaches the threshold and the
  #    learner honestly stays at 0.10 s (no estimate) instead of
  #    claiming the 0.50 s edge. In-range values are clamped to
  #    0.05..0.50 s (see the 0.00 s case below and test 4).
  learner = run_case(Learner, 0.80, seconds=150, seed=7)
  ok &= check("true 0.80s (outside range) -> no false estimate",
              learner.status == 0 and learner.delay == 0.10,
              "-> status=%d learned %.3fs" % (learner.status, learner.delay))
  learner = run_case(Learner, 0.00, seconds=150, seed=7)
  ok &= check("true 0.00s (edge peak) -> no false estimate",
              learner.status == 0 and learner.delay == 0.10,
              "-> status=%d learned %.3fs" % (learner.status, learner.delay))

  # 3. no excitation: constant angle must NOT produce an estimate
  learner = Learner(initial_delay=0.10)
  for _ in range(int(120 / 0.05)):
    learner.update(0.0, 0.0, True)
  ok &= check("no excitation -> no estimate",
              learner.status == 0 and learner.delay == 0.10,
              "status=%d delay=%.3f" % (learner.status, learner.delay))

  # 4. initial delay out of range is clamped; before any estimate
  #    the effective delay is the (clamped) initial value, 0.10 s
  ok &= check("initial 2.0s clamped to 0.50s",
              Learner(initial_delay=2.0).initial_delay == 0.50)
  ok &= check("initial -1s clamped to 0.05s",
              Learner(initial_delay=-1.0).initial_delay == 0.05)
  ok &= check("effective delay before estimate is 0.10s",
              Learner(initial_delay=0.10).effective_delay == 0.10)

  # 5. missing files fall back safely and never raise
  #    (on this computer /data/... does not exist, same as a fresh EON)
  try:
    pid, _ = mod.read_preset()
    mode, fixed = mod.read_delay_mode()
    mod.log_lat_row("0.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0")
    ok &= check("missing preset file -> preset 0", pid == 0, "pid=%d" % pid)
    ok &= check("missing mode file -> learn-only", (mode, fixed) == ("learn", None),
                "mode=%s" % mode)
    ok &= check("log to missing /data does not raise", True)
  except Exception as e:
    ok &= check("missing files never raise", False, str(e))

  # 6. mode / preset file parsing, via temp files (monkeypatched paths)
  def write_tmp(text):
    fd, path = tempfile.mkstemp()
    with os.fdopen(fd, "w") as f:
      f.write(text)
    return path
  old_mode, old_preset = mod.DELAY_MODE_PATH, mod.PRESET_PATH
  try:
    for text, want in [("use", ("use", None)), ("off", ("off", None)),
                       ("0.25", ("fixed", 0.25)), ("bad", ("learn", None)),
                       ("99", ("learn", None)), ("", ("learn", None))]:
      p = write_tmp(text)
      mod.DELAY_MODE_PATH = p
      got = mod.read_delay_mode()
      os.unlink(p)
      ok &= check("mode file %r -> %s" % (text, want), got == want, "got %s" % (got,))
    for text, want in [("1", 1), ("2", 2), ("99", 0), ("bad", 0), ("", 0)]:
      p = write_tmp(text)
      mod.PRESET_PATH = p
      got, _ = mod.read_preset()
      os.unlink(p)
      ok &= check("preset file %r -> %d" % (text, want), got == want, "got %d" % got)
  finally:
    mod.DELAY_MODE_PATH, mod.PRESET_PATH = old_mode, old_preset

  # 7. preset clamping: unknown preset id falls back to A
  ok &= check("unknown preset 99 -> A (kp 0.28)",
              mod.clamped_preset(99)["kpV"] == [0.28])

  # 8. v2: noisy actual angle like the real rig (2026-12-07 CSV:
  #    raw rate corr ~0.55 median). With smoothing the learner must
  #    still recover the delay; v1's 0.85 raw gate never could.
  learner = run_case(Learner, 0.15, seconds=240, seed=3, noise=0.35)
  ok &= check("noisy rig 0.15s recovered (v2 smoothing)",
              learner.status == 1 and abs(learner.delay - 0.15) <= 0.05,
              "-> learned %.3fs status=%d corr=%.2f blocks=%d" % (
                learner.delay, learner.status, learner.corr,
                len(learner.block_means)))

  # 9. v2 diagnostics: every attempt records valid fraction and the
  #    raw peak, even when rejected; CSV header carries the new columns
  ok &= check("diagnostics recorded (valid_frac/raw corr/raw lag)",
              learner.last_valid_frac > 0.99 and learner.last_raw_corr > 0.6
              and 0.0 <= learner.last_raw_lag <= 0.50,
              "valid=%.2f raw_corr=%.2f raw_lag=%.2f" % (
                learner.last_valid_frac, learner.last_raw_corr,
                learner.last_raw_lag))
  ok &= check("CSV header has 27 columns incl. diagnostics",
              len(mod.LOG_HEADER.strip().split(",")) == 27
              and "delay_valid_frac" in mod.LOG_HEADER
              and "steer_pressed" in mod.LOG_HEADER)

  # 10. cycle mode: preset file "cycle" -> A->B->C->A on advance,
  #     state persisted; fixed 0/1/2 turns cycle off
  old_preset, old_state = mod.PRESET_PATH, mod.PRESET_STATE_PATH
  try:
    p_preset, p_state = write_tmp("cycle"), write_tmp("0")
    mod.PRESET_PATH, mod.PRESET_STATE_PATH = p_preset, p_state
    seq = [mod.read_preset()[0]]
    for _ in range(3):
      mod.advance_preset_cycle()
      seq.append(mod.read_preset()[0])
    ok &= check("cycle advances A->B->C->A", seq == [0, 1, 2, 0],
                "seq=%s" % (seq,))
    ok &= check("cycle enabled detected", mod.preset_cycle_enabled())
    with open(p_preset, "w") as f:
      f.write("2")
    ok &= check("fixed preset 2 overrides cycle state",
                mod.read_preset()[0] == 2 and not mod.preset_cycle_enabled())
    with open(p_state, "w") as f:
      f.write("bad")
    with open(p_preset, "w") as f:
      f.write("cycle")
    ok &= check("corrupt cycle state -> A", mod.read_preset()[0] == 0)
    os.unlink(p_preset)
    os.unlink(p_state)
  finally:
    mod.PRESET_PATH, mod.PRESET_STATE_PATH = old_preset, old_state

  print("ALL PASS" if ok else "SOME CHECKS FAILED")
  return 0 if ok else 1


if __name__ == "__main__":
  sys.exit(main())
