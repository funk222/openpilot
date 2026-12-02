#!/usr/bin/env python3
"""SSH live viewer for odyssey-lat-delay-learn (run ON the EON over SSH).

  python3 /data/openpilot/tools/odyssey_lat_view.py

Reads /data/odyssey_lat_live.csv (written at 10 Hz by LatControlPID)
and prints a 1 Hz human-readable line, so a passenger / laptop over
the phone hotspot can watch the same numbers Muse asks about on the
voice call. Ctrl-C to stop. No openpilot imports — plain file tailing.
Delay columns (if present): delay_s corr conf blocks status used_s.
"""
import argparse
import os
import time

CSV = "/data/odyssey_lat_live.csv"


def parse(path):
  try:
    with open(path, "r") as f:
      lines = f.readlines()
  except OSError:
    return None
  for line in reversed(lines):
    line = line.strip()
    if not line or line.startswith("t,"):
      continue
    parts = line.split(",")
    if len(parts) < 16:
      continue
    try:
      return [float(x) for x in parts]
    except ValueError:
      continue
  return None


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--csv", default=CSV)
  ap.add_argument("--interval", type=float, default=1.0)
  args = ap.parse_args()
  print("odyssey lat live — preset 0=A current, 1=B smoother, 2=C smoothest")
  print("mph act preset | des deg act deg err | P I F out | curv sr stiff off")
  last = None
  while True:
    row = parse(args.csv)
    if row is None:
      print("waiting for %s ... (drive with openpilot engaged)" % args.csv)
    elif row != last:
      last = row
      (t, mph, act, preset, des, ang, err, p, i, f, out,
       curv, sr, stiff, off, tq) = row[:16]
      delay_txt = ""
      if len(row) >= 22:
        dly, dcorr, dconf, dblocks, dstatus, dused = row[16:22]
        delay_txt = " | delay %.2fs corr %.2f %s used %.2f" % (
          dly, dcorr, "EST" if int(dstatus) else "learn", dused)
      print("%5.1f %3s P%d | %6.2f %6.2f %+6.2f | %+5.2f %+5.2f %+5.2f %+5.2f | "
            "%+.4f sr %.2f st %.2f off %+.1f%s" % (
              mph, "ENG" if act else "off", int(preset), des, ang, err,
              p, i, f, out, curv, sr, stiff, off, delay_txt))
    time.sleep(args.interval)


if __name__ == "__main__":
  main()
