#!/usr/bin/env python3
"""
analyse_echelon.py - identifie, a partir d'un log de essai_echelon.py, un modele
d'ordre 1 avec retard pour la vitesse lineaire et la vitesse angulaire :

        G(s) = K * exp(-td s) / (tau s + 1)

METHODE (v2) : la vitesse publiee dans /odom est tres bruitee (oscillation de periode
~3 echantillons, pics isoles). On ajuste donc le modele sur le signal INTEGRE :
distance parcourue (lineaire) et cap deplie (angulaire), qui moyennent ce bruit.
   montee : s(t) = K u [ (t-td) - tau (1 - exp(-(t-td)/tau)) ]   (t > td)
   arret  : s(t) = s0 + Y0 [ g(t) - g(0) ] ,  g = t avant td, puis td + tau (1 - exp(-(t-td)/tau))
Pur Python (pas de numpy).

Usage : python3 analyse_echelon.py echelon_01.csv
"""
import csv
import math
import sys


def mean(a):
    return sum(a) / len(a) if a else float("nan")


def std(a):
    m = mean(a)
    return math.sqrt(sum((x - m) ** 2 for x in a) / len(a)) if a else float("nan")


def slope(ts, ys):
    """Pente par moindres carres."""
    mt, my = mean(ts), mean(ys)
    den = sum((t - mt) ** 2 for t in ts)
    return sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / den


TDS = [0.01 * k for k in range(0, 51)]
TAUS = [0.01 * k for k in range(1, 31)] + [0.32 + 0.02 * k for k in range(25)]


def fit_up(ts, ss):
    best = None
    for td in TDS:
        for tau in TAUS:
            f = [0.0 if t < td else (t - td) - tau * (1 - math.exp(-(t - td) / tau)) for t in ts]
            ff = sum(a * a for a in f)
            if ff <= 0:
                continue
            amp = sum(s * a for s, a in zip(ss, f)) / ff
            err = sum((s - amp * a) ** 2 for s, a in zip(ss, f))
            if best is None or err < best[0]:
                best = (err, amp, td, tau)
    err, amp, td, tau = best
    return amp, td, tau, math.sqrt(err / len(ts))


def fit_down(ts, ss, y0):
    """Amplitude y0 (vitesse au moment de l'arret) imposee ; ajuste td et tau."""
    g = lambda t, td, tau: t if t < td else td + tau * (1 - math.exp(-(t - td) / tau))
    best = None
    for td in TDS:
        for tau in TAUS:
            g0 = g(ts[0], td, tau)
            err = sum((s - y0 * (g(t, td, tau) - g0)) ** 2 for t, s in zip(ts, ss))
            if best is None or err < best[0]:
                best = (err, td, tau)
    err, td, tau = best
    return td, tau, math.sqrt(err / len(ts))


def analyse_axe(R, sig, T, nom, up_ph, down_ph, ccol, tcol, unit, sunit, scale, scale_unit):
    idx = lambda ph: [i for i, r in enumerate(R) if r["phase"] == ph]
    up, dn, pre = idx(up_ph), idx(down_ph), idx("pre")
    if len(up) < 10 or len(dn) < 10 or not pre:
        print(f"\n[{nom}] pas assez de points (phases {up_ph}/{down_ph}) : essai incomplet ?")
        return None
    u = float(R[up[0]][ccol])
    t_s = float(R[up[0]]["t_change"])
    ref = sig[pre[-1]]
    ts = [T[i] - t_s for i in up]
    ss = [sig[i] - ref for i in up]
    print(f"\n===== {nom} : echelon de {u:g} {unit} =====")

    # --- mesure de vitesse publiee dans /odom : bruit et pics ---
    vodom = [float(R[i][tcol]) for i in up]
    good = [v for v in vodom if abs(v) <= 3 * abs(u)]
    nrej = len(vodom) - len(good)
    pal = [float(R[i][tcol]) for i in up if T[i] - t_s > ts[-1] - 1.5 and abs(float(R[i][tcol])) <= 3 * abs(u)]
    if nrej:
        print(f"valeurs aberrantes rejetees dans la vitesse /odom : {nrej} (|v| > 3 x consigne)")
    print(f"vitesse /odom sur le palier : moyenne {mean(pal):.4f} {unit}, "
          f"ecart-type {std(pal):.4f} ({100 * std(pal) / abs(mean(pal)):.0f} % de la moyenne)")

    # --- gain statique par la pente du signal integre ---
    tail = [(t, s) for t, s in zip(ts, ss) if t > ts[-1] - 1.5]
    y_ss = slope([a for a, _ in tail], [b for _, b in tail])
    print(f"vitesse etablie (pente de {sunit} sur la derniere 1,5 s) : {y_ss:.4f} {unit} "
          f"-> GAIN STATIQUE = {y_ss / u:.3f}")

    # --- montee ---
    amp, td, tau, rms = fit_up(ts, ss)
    tot = abs(ss[-1])
    print(f"MONTEE : K = {amp / u:.3f} ; retard td = {td * 1000:.0f} ms ; tau = {tau * 1000:.0f} ms "
          f"(td + tau = {(td + tau) * 1000:.0f} ms) ; residu rms = {rms * scale:.2f} {scale_unit} "
          f"({100 * rms / tot:.1f} % du deplacement)")

    # --- arret ---
    t_s2 = float(R[dn[0]]["t_change"])
    t2 = [T[i] - t_s2 for i in dn]
    s2 = [sig[i] - sig[dn[0]] for i in dn]
    td2, tau2, rms2 = fit_down(t2, s2, y_ss)
    print(f"ARRET  : retard td = {td2 * 1000:.0f} ms ; tau = {tau2 * 1000:.0f} ms "
          f"(td + tau = {(td2 + tau2) * 1000:.0f} ms) ; residu rms = {rms2 * scale:.2f} {scale_unit}")
    tail2 = [(t, s) for t, s in zip(t2, s2) if t > t2[-1] - 1.0]
    v_end = slope([a for a, _ in tail2], [b for _, b in tail2])
    print(f"deplacement apres l'ordre d'arret : {s2[-1] * scale:.1f} {scale_unit} ; "
          f"vitesse en fin d'arret : {v_end:+.4f} {unit} (doit etre ~0)")

    ok = rms / tot < 0.03
    print("-> modele d'ordre 1 avec retard : " + ("BON ajustement (residu < 3 %)" if ok else
          "ajustement moyen (residu > 3 %) : reponse plus complexe, a regarder sur une courbe"))
    return y_ss / u, td, tau, td2, tau2


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    f = sys.argv[1]
    R = list(csv.DictReader(open(f)))
    T = [float(r["t"]) for r in R]
    print(f"{f} : {len(R)} lignes, duree {T[-1]:.1f} s")
    dts = [b - a for a, b in zip(T, T[1:])]
    print(f"pas d'odometrie : moyen {1000 * mean(dts):.0f} ms, min {1000 * min(dts):.0f}, max {1000 * max(dts):.0f} ms")

    # signaux integres : distance cumulee et cap deplie
    X = [float(r["x"]) for r in R]
    Y = [float(r["y"]) for r in R]
    P = [float(r["phi"]) for r in R]
    D = [0.0]
    PH = [P[0]]
    for i in range(1, len(R)):
        D.append(D[-1] + math.hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]))
        PH.append(PH[-1] + (P[i] - P[i - 1] + math.pi) % (2 * math.pi) - math.pi)

    phases = {r["phase"] for r in R}
    lin = rot = None
    if "lin" in phases and "rot" in phases:
        lin = analyse_axe(R, D, T, "VITESSE LINEAIRE (ligne droite)", "lin", "rest1", "v_cmd", "v_odom",
                          "m/s", "distance", 1000.0, "mm")
        rot = analyse_axe(R, PH, T, "VITESSE ANGULAIRE (rotation sur place)", "rot", "rest2", "w_cmd", "w_odom",
                          "rad/s", "cap", 1000.0, "mrad")

        seg = [i for i, r in enumerate(R) if r["phase"] in ("lin", "rest1")]
        d = math.hypot(X[seg[-1]] - X[seg[0]], Y[seg[-1]] - Y[seg[0]])
        print(f"\ndistance parcourue selon l'odometrie (avance + arret) : {d:.3f} m")
        d2 = math.hypot(X[-1] - X[seg[0]], Y[-1] - Y[seg[0]])
        print(f"deplacement odometrie debut -> fin de l'essai complet : {d2:.3f} m "
              "(a comparer a ta mesure au metre ruban, voir MESURES AU SOL)")
        seg = [i for i, r in enumerate(R) if r["phase"] in ("rot", "rest2")]
        a = PH[seg[-1]] - PH[seg[0]]
        print(f"rotation selon l'odometrie (rotation + arret) : {math.degrees(a):.1f} deg")
        c = 2 * 0.5 * math.sin(abs(a) / 2)
        print("\n===== MESURES AU SOL a faire =====")
        print(f"  distance : ruban entre le centre de l'axe des roues au depart et a la fin (odometrie : {d2:.3f} m)")
        print(f"  angle    : deux reperes a 0,50 m du centre, sur l'axe avant du robot au depart et a la fin ;")
        print(f"             corde attendue si l'odometrie est juste = {c:.3f} m ; angle reel = 2 asin(corde / 1,0)")

    if "combo" in phases:
        print("\n##### ECHELON COMBINE (conditions du cercle) #####")
        cl = analyse_axe(R, D, T, "VITESSE LINEAIRE (en courbe)", "combo", "rest3", "v_cmd", "v_odom",
                         "m/s", "distance", 1000.0, "mm")
        cw = analyse_axe(R, PH, T, "VITESSE ANGULAIRE (en courbe)", "combo", "rest3", "w_cmd", "w_odom",
                         "rad/s", "cap", 1000.0, "mrad")
        if cl and cw:
            i = next(i for i, r in enumerate(R) if r["phase"] == "combo")
            vc, wc = float(R[i]["v_cmd"]), float(R[i]["w_cmd"])
            print(f"\ngain lineaire en courbe = {cl[0]:.3f} (ligne droite : voir ci-dessus / 0.998 mesure)")
            print(f"gain angulaire en courbe = {cw[0]:.3f}")
            print(f"rayon commande {vc / wc:.3f} m -> rayon realise {cl[0] * vc / (cw[0] * wc):.3f} m")

    if lin and rot:
        print("\n===== RESUME pour la boucle interne =====")
        print(f"  lineaire : K = {lin[0]:.3f} ; retard equivalent (td + tau) montee {1000 * (lin[1] + lin[2]):.0f} ms, "
              f"arret {1000 * (lin[3] + lin[4]):.0f} ms")
        print(f"  angulaire: K = {rot[0]:.3f} ; retard equivalent (td + tau) montee {1000 * (rot[1] + rot[2]):.0f} ms, "
              f"arret {1000 * (rot[3] + rot[4]):.0f} ms")
        print("  (td et tau separes sont mal determines a 20 Hz : retiens td + tau, +/- 50 ms)")


if __name__ == "__main__":
    main()
