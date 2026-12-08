#!/usr/bin/env python3
"""diag_pic.py - locate the error peak of a tracking log and look for odometry glitches.
Usage: python3 diag_pic.py grand_cercle_r05_1t.csv"""
import csv
import math
import sys

rows = list(csv.DictReader(open(sys.argv[1])))
t = [float(r["t"]) for r in rows]
t0 = t[0]
x = [float(r["x"]) for r in rows]
y = [float(r["y"]) for r in rows]
e = [math.hypot(float(r["xe"]), float(r["ye"])) for r in rows]

# 1) When does the largest tracking error happen?
i = max(range(len(e)), key=lambda k: e[k])
print(f"max error {e[i]*1000:.1f} mm at t = {t[i]-t0:.2f} s")

# 2) Largest jump of the measured pose between two steps (normal: about 6 mm at 0.12 m/s and 20 Hz)
jump = [math.hypot(x[k+1] - x[k], y[k+1] - y[k]) for k in range(len(rows) - 1)]
j = max(range(len(jump)), key=lambda k: jump[k])
print(f"largest pose jump {jump[j]*1000:.1f} mm at t = {t[j]-t0:.2f} s")

# 3) Longest sequence of identical poses (odometry not updated: 1 step is normal, more is a freeze)
run = best = 0
t_best = 0.0
for k in range(1, len(rows)):
    run = run + 1 if (x[k] == x[k-1] and y[k] == y[k-1]) else 0
    if run > best:
        best, t_best = run, t[k] - t0
print(f"longest frozen pose: {best} steps ({best*0.05:.2f} s), ending at t = {t_best:.2f} s")

# 4) Share of control steps that reused the previous pose (stale odometry)
stale = sum(1 for k in range(1, len(rows)) if x[k] == x[k-1] and y[k] == y[k-1])
print(f"stale poses: {stale} of {len(rows)-1} steps ({100*stale/(len(rows)-1):.0f} %)")
