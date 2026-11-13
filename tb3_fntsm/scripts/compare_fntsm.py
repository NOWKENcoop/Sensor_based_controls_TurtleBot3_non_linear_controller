#!/usr/bin/env python3
"""
compare_fntsm.py - compare des logs du robot reel (tracking_node.py) avec / sans boucle interne FNTSM.

Meme logique que inner_loop_robot_sim.py, sur les logs reels. Pour chaque fichier (phase TRACK seulement,
temps compte depuis l'engagement) :
  err moy / max   : erreur de position LOGGEE (mm)  = pose /odom vue par le controleur (pas la verite terrain)
  avant/pend./apres : erreur moyenne avant, pendant, apres la fenetre de perturbation [t0, t1)
  pic, retour     : erreur max apres t0 ; duree pour rester < 15 mm apres ce pic ('jamais' / '0.0' = pic < 15 mm)
  rug v, rug w    : variation moyenne de v_cmd, w_cmd d'un pas au suivant (agitation de la commande)
  dw pend., dv    : (vitesse mesuree - consigne Kanayama) : w pendant la fenetre, v sur tout le suivi
                    -> independant de l'age de la pose /odom ; necessite les colonnes v_meas, w_meas
                    (presentes si boucle interne, perturbation ou log_extra:=true)

Usage :  python3 compare_fntsm.py fntsm_nominal_sans.csv fntsm_nominal_avec.csv \\
                                  fntsm_biaisw_sans.csv fntsm_biaisw_avec.csv --t0 10 --t1 25
"""
import argparse
import csv
import math
import os


def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "TRACK"]
    if not rows:
        raise SystemExit(f"{path} : aucune ligne TRACK")
    t0 = float(rows[0]["t"])
    d = {"t": [float(r["t"]) - t0 for r in rows]}
    d["e"] = [1000 * math.hypot(float(r["xe"]), float(r["ye"])) for r in rows]
    d["phie"] = [abs(math.degrees(float(r["phie"]))) for r in rows]
    d["v"] = [float(r["v_cmd"]) for r in rows]
    d["w"] = [float(r["w_cmd"]) for r in rows]
    d["extra"] = "v_meas" in rows[0]
    if d["extra"]:
        for k in ("vd", "wd", "v_meas", "w_meas"):
            d[k] = [float(r[k]) for r in rows]
    return d


def mean(x):
    return sum(x) / len(x) if x else float("nan")


def rough(x):
    return mean([abs(a - b) for a, b in zip(x, x[1:])])


def analyse(d, t0, t1):
    t, e = d["t"], d["e"]
    out = {"n": len(t), "dur": t[-1]}
    out["moy"], out["max"], out["cap"] = mean(e), max(e), mean(d["phie"])
    out["avant"] = mean([x for a, x in zip(t, e) if a < t0])
    out["pend"] = mean([x for a, x in zip(t, e) if t0 <= a < t1])
    out["apres"] = mean([x for a, x in zip(t, e) if a >= t1])
    post = [(a, x) for a, x in zip(t, e) if a >= t0]
    pk = max(post, key=lambda z: z[1])
    out["pic"] = pk[1]
    out["rec"] = next((a - pk[0] for a, x in post if a >= pk[0] and all(x2 < 15 for a2, x2 in post if a2 >= a)),
                      float("nan"))
    out["rug_v"], out["rug_w"] = rough(d["v"]), rough(d["w"])
    if d["extra"]:
        sel = [i for i, a in enumerate(t) if a >= 2.0]                      # sans le transitoire d'engagement
        out["dv"] = mean([d["v_meas"][i] - d["vd"][i] for i in sel])
        win = [i for i, a in enumerate(t) if t0 <= a < t1]
        out["dw"] = mean([d["w_meas"][i] - d["wd"][i] for i in win])
        pre = [i for i, a in enumerate(t) if 2.0 <= a < t0]
        out["dw_av"] = mean([d["w_meas"][i] - d["wd"][i] for i in pre])
        out["ddw"] = out["dw"] - out["dw_av"]                              # effet net de la perturbation
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fichiers", nargs="+")
    ap.add_argument("--t0", type=float, default=10.0, help="debut de la perturbation (s de suivi)")
    ap.add_argument("--t1", type=float, default=25.0, help="fin de la perturbation (s de suivi)")
    a = ap.parse_args()
    res = [(os.path.basename(f).replace(".csv", ""), analyse(load(f), a.t0, a.t1)) for f in a.fichiers]
    nm = max(len(n) for n, _ in res)
    print(f"fenetre de perturbation : [{a.t0}, {a.t1}) s de suivi ; erreurs en mm (erreur LOGGEE)\n")
    print(f"{'fichier':{nm}s} | {'dur':>5s} | {'moy':>5s} {'max':>5s} {'cap':>5s} | {'avant':>5s} {'pend.':>5s} "
          f"{'apres':>5s} | {'pic':>5s} {'retour':>6s} | {'rug v':>6s} {'rug w':>6s} | {'dw pend':>8s} {'dw avant':>8s} {'effet':>7s} {'dv':>7s}")
    for n, o in res:
        rec = "jamais" if math.isnan(o["rec"]) else f"{o['rec']:5.1f}s"
        dw = (f"{o['dw']:+8.3f} {o['dw_av']:+8.3f} {o['ddw']:+7.3f} {o['dv']:+7.3f}" if "dw" in o
              else f"{'-':>8s} {'-':>8s} {'-':>7s} {'-':>7s}")
        print(f"{n:{nm}s} | {o['dur']:5.1f} | {o['moy']:5.1f} {o['max']:5.1f} {o['cap']:4.1f}° | {o['avant']:5.1f} "
              f"{o['pend']:5.1f} {o['apres']:5.1f} | {o['pic']:5.1f} {rec:>6s} | {o['rug_v']:6.4f} {o['rug_w']:6.4f} | {dw}")
    print("\ncap = erreur de cap moyenne ; rug = variation moyenne de la commande par pas ; "
          "dw, dv = vitesse mesuree moins consigne Kanayama (rad/s, m/s) ; "
          "effet = dw pendant - dw avant = deviation de vitesse causee par la perturbation")


if __name__ == "__main__":
    main()
