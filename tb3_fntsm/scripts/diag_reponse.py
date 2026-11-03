#!/usr/bin/env python3
"""Compare vitesses COMMANDEES et vitesses REELLES (deduites de l'odometrie) dans un log de tracking_node.
Usage : python3 diag_reponse.py reel_r30.csv [fenetre_s=2.0]
Pur Python (pas de numpy)."""
import csv, math, sys
f = sys.argv[1]; W = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
R = list(csv.DictReader(open(f)))
t = [float(r["t"]) for r in R]; x = [float(r["x"]) for r in R]; y = [float(r["y"]) for r in R]
ph = [float(r["phi"]) for r in R]; vc = [float(r["v_cmd"]) for r in R]; wc = [float(r["w_cmd"]) for r in R]
for i in range(1, len(ph)):                      # deroulage du cap
    while ph[i] - ph[i - 1] > math.pi: ph[i] -= 2 * math.pi
    while ph[i] - ph[i - 1] < -math.pi: ph[i] += 2 * math.pi
print(f"{f} : {len(R)} lignes, pas moyen {(t[-1]-t[0])/(len(t)-1)*1000:.0f} ms")
print(f"{'t(s)':>6} {'v_cmd':>7} {'v_reel':>7} {'rapport':>8} | {'w_cmd':>7} {'w_reel':>7} {'rapport':>8}")
sv = sw = n = 0; i = 0
while True:
    j = i
    while j < len(t) and t[j] - t[i] < W: j += 1
    if j >= len(t): break
    dt = t[j] - t[i]
    d = sum(math.hypot(x[k+1]-x[k], y[k+1]-y[k]) for k in range(i, j))
    va = d / dt; wa = (ph[j] - ph[i]) / dt
    vm = sum(vc[i:j]) / (j - i); wm = sum(wc[i:j]) / (j - i)
    rv = va / vm if vm else float("nan"); rw = wa / wm if wm else float("nan")
    print(f"{t[i]-t[0]:6.1f} {vm:7.3f} {va:7.3f} {rv:8.2f} | {wm:7.3f} {wa:7.3f} {rw:8.2f}")
    sv += rv; sw += rw; n += 1; i = j
if n:
    print(f"\nrapport moyen vitesse reelle/commandee : lineaire {sv/n:.2f}, angulaire {sw/n:.2f} (1.00 = le robot fait ce qu'on lui demande)")
