#!/usr/bin/env python3
"""Trace un log de tracking_node : python3 plot_log.py tracking_log.csv [sortie.png]"""
import csv, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

f = sys.argv[1] if len(sys.argv) > 1 else "tracking_log.csv"
out = sys.argv[2] if len(sys.argv) > 2 else f.replace(".csv", ".png")
rows = list(csv.DictReader(open(f)))
col = lambda k: np.array([float(r[k]) for r in rows])
t, st = col("t"), [r["state"] for r in rows]
t = t - t[0]
x, y, xr, yr = col("x"), col("y"), col("xr"), col("yr")
xe, ye, phie = col("xe"), col("ye"), col("phie")
v, w = col("v_cmd"), col("w_cmd")
trk = np.array([s == "TRACK" for s in st])
fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
ax[0].plot(xr[trk], yr[trk], "k--", lw=0.8, label="reference")
ax[0].plot(x, y, "C0", label="robot"); ax[0].plot(x[0], y[0], "C3o", label="depart")
ax[0].set_aspect("equal"); ax[0].legend(); ax[0].grid(alpha=0.3); ax[0].set_title("Trajectoire (odom)")
ax[1].plot(t[trk], np.hypot(xe, ye)[trk], label="|erreur position| (m)")
ax[1].plot(t[trk], np.abs(phie)[trk], label="|erreur cap| (rad)"); ax[1].legend(); ax[1].grid(alpha=0.3)
ax[1].set_xlabel("t (s)"); ax[1].set_title("Erreurs (phase TRACK)")
ax[2].plot(t, v, label="v_cmd (m/s)"); ax[2].plot(t, w, label="w_cmd (rad/s)")
ax[2].legend(); ax[2].grid(alpha=0.3); ax[2].set_xlabel("t (s)"); ax[2].set_title("Commandes")
fig.tight_layout(); fig.savefig(out, dpi=100)
e = np.hypot(xe, ye)[trk]
print(f"{len(rows)} lignes ; TRACK : {trk.sum()} pas ; erreur position moyenne {e.mean():.3f} m, max {e.max():.3f} m")
print("v_cmd min :", v.min(), "(negatif = marche arriere)")
print("figure :", out)
