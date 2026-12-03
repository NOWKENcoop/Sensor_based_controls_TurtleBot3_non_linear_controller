#!/usr/bin/env python3
"""
inner_loop_robot_sim.py - compare, sur le robot reel simule (modele valide, robot_model_sim.py),
le suivi SANS boucle interne et AVEC la boucle interne FNTSM adaptee (inner_loop.py).

Meme robot que robot_model_sim : gains 0.997 / 0.947, retard ~0.15 s, troncature au centieme,
plafond de roue, pose /odom vieillie de 40 ms. En plus : la vitesse MESUREE vue par la boucle interne
est bruitee comme /odom reel (oscillation +/-22 % de periode 3, pics isoles).

COHERENCE SIMULATEUR / ROBOT : la chaine de commande est exactement celle de tracking_node.py,
avec les MEMES classes :
      Tracker.step -> InnerLoop.step -> Perturbation -> Tracker._sat -> CmdQuantizer -> robot
Les perturbations sont celles que l'on injecte sur le robot reel (parametres pert_* du noeud),
pas des modifications de la plante : un scenario simule se rejoue donc tel quel sur le robot.

Scenarios (R = 0.3 m, v_ref = 0.12 m/s, 40 s de suivi ; t = temps de suivi depuis l'engagement) :
  nominal   : aucune perturbation
  biais_w   : biais de +0.06 rad/s sur la commande angulaire de t = 10 a 25 s
  choc_w    : impulsion de +0.3 rad/s sur la commande angulaire pendant 0.6 s a t = 15 s
  gain_w    : la commande angulaire est multipliee par 0.8 a partir de t = 10 s (actionneur degrade)
  gain_v    : la commande lineaire est multipliee par 0.8 a partir de t = 10 s

Usage :  python3 inner_loop_robot_sim.py                 (tableau de comparaison)
         python3 inner_loop_robot_sim.py --k1 4 --k2 0.6
         python3 inner_loop_robot_sim.py --seeds 5        (moyenne sur 5 tirages de bruit de mesure)
"""
import argparse
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tracking_core import Circle, Tracker, CmdQuantizer, Perturbation  # noqa: E402
from inner_loop import InnerLoop, MovingAverage3                       # noqa: E402
from robot_model_sim import Axe, DT, TS, L                             # noqa: E402

PAT = [-0.15, -0.15, 0.30]      # oscillation de periode 3 de la vitesse /odom (mesuree : +/-22 %)
FOREVER = 1e9

# arguments de Perturbation(t0, t1, v_bias, w_bias, v_gain, w_gain, period, on) ; memes limites que le noeud
SCEN = {
    "nominal": dict(),
    "biais_w": dict(t0=10.0, t1=25.0, w_bias=0.06),
    "choc_w": dict(t0=15.0, t1=15.6, w_bias=0.30),
    "gain_w": dict(t0=10.0, t1=FOREVER, w_gain=0.8),
    "gain_v": dict(t0=10.0, t1=FOREVER, v_gain=0.8),
    # perturbation REPETEE pendant le parcours (period, on : rafales de `on` s toutes les `period` s, des t0)
    "chocs_w": dict(t0=5.0, t1=FOREVER, w_bias=0.30, period=4.0, on=0.4),
    "rafales_w": dict(t0=5.0, t1=FOREVER, w_bias=0.10, period=5.0, on=1.5),
    "chocs_moy": dict(t0=5.0, t1=FOREVER, w_bias=0.60, period=4.0, on=1.0),
    "chocs_fort": dict(t0=5.0, t1=FOREVER, w_bias=1.00, period=4.0, on=1.0),
}


VARIANTS = ("none", "ff", "fntsm", "dob", "fntsm_dob")


def make_loop(variant, p):
    """Meme correspondance que tracking_node.py (parametre inner_loop)."""
    if variant == "none":
        return None
    return InnerLoop(k1v=p.k1v, k2v=p.k2v, k1w=p.k1, k2w=p.k2, ts=TS,
                     meas_eq=p.meas_eq, cmax_v=p.cmax_v, cmax_w=p.cmax_w,
                     dvd_tau=getattr(p, "dvd_tau", 0.15), corr_tau=getattr(p, "corr_tau", 0.0),
                     sliding=("fntsm" in variant),
                     dob_tau=(getattr(p, "dob_tau", 0.3) if "dob" in variant else 0.0),
                     dob_hold=getattr(p, "dob_hold", 0.5))


def simulate(traj_fn, duration, inner, pert_kw, p, seed=1, trace=None):
    """inner : variante (str, voir VARIANTS) ; True / False acceptes (fntsm / none).
    trace : dict optionnel, rempli avec t, dh_w, dh_v (perturbation estimee par l'observateur) et w_pert (biais w injecte)."""
    variant = inner if isinstance(inner, str) else ("fntsm" if inner else "none")
    rng = random.Random(seed)
    # plante reelle ; le controleur garde le modele NOMINAL identifie (ecart possible : --plant-k, --plant-td)
    kscale, tdadd = getattr(p, "plant_k", 1.0), getattr(p, "plant_td", 0.0)
    ax_v = Axe(0.997 * kscale, 0.11 + tdadd, 0.06)
    ax_w = Axe(0.947 * kscale, 0.04 + tdadd, 0.09)
    pose = [0.0, 0.0, 0.0]
    hist = [tuple(pose)] * (round(0.04 / DT) + 1)
    traj = traj_fn()
    tr = Tracker(traj, mode="hybrid", kx=1.7, ky=30.0, kphi=6.0, v_roue_max=0.20)
    quant = CmdQuantizer("sd")
    pert = Perturbation(**pert_kw)
    loop = make_loop(variant, p)
    mav, maw = MovingAverage3(1.0), MovingAverage3(4.0)
    v_real = w_real = 0.0
    vm = wm = 0.0
    k = 0
    t = 0.0
    T, E, ET, WC, VC = [], [], [], [], []
    inner_on = False
    for _ in range(int(200 / TS)):
        s_before = tr.s
        # mesure de vitesse /odom (bruitee comme le robot reel), mise a jour a 20 Hz
        pat = PAT[k % 3]
        vm = mav(v_real * (1 + pat + rng.gauss(0, p.noise)) + rng.gauss(0, 0.002))
        wm = maw(w_real * (1 + pat + rng.gauss(0, p.noise)) + rng.gauss(0, 0.004))
        ps = hist[0]
        if p.pose_noise > 0:                            # bruit de la pose /odom (mm -> m ; cap : meme ordre)
            sn = p.pose_noise / 1000.0
            ps = (ps[0] + rng.gauss(0, sn), ps[1] + rng.gauss(0, sn), ps[2] + rng.gauss(0, 2 * sn))
        v_d, w_d, info = tr.step(ps, TS)                # le controleur voit une pose vieillie (et bruitee)
        trk = info["state"] == "TRACK"
        v_c, w_c = v_d, w_d
        if loop is not None and trk:
            if not inner_on:
                loop.reset(vm, wm)
                inner_on = True
            v_c, w_c = tr._sat(*loop.step(v_d, w_d, vm, wm, TS))
            loop.note_sent(v_c, w_c)
            if trace is not None:
                trace.setdefault("t", []).append(s_before)
                trace.setdefault("dh_w", []).append(loop.d_hat[1])
                trace.setdefault("dh_v", []).append(loop.d_hat[0])
        elif not trk:
            inner_on = False
        if trk:
            v_s, w_s = pert(v_c, w_c, tr.s)
        else:
            v_s, w_s = v_c, w_c
        v_s, w_s = tr._sat(v_s, w_s)
        k += 1
        if trk:
            xe_t, ye_t = tr.kanayama(tuple(pose), traj.ref(s_before))[2][:2]   # erreur VRAIE
            T.append(s_before)
            E.append(math.hypot(info["xe"], info["ye"]))
            ET.append(math.hypot(xe_t, ye_t))
            WC.append(w_c)
            VC.append(v_c)
        if tr.t_engage is not None and tr.state == "TRACK" and tr.s >= duration:
            break
        v_s, w_s = quant(v_s, w_s)                      # compensation de la troncature
        v_s, w_s = int(v_s * 100) / 100.0, int(w_s * 100) / 100.0     # robot : troncature
        for _ in range(round(TS / DT)):
            v, w = ax_v.step(v_s), ax_w.step(w_s)
            vr = max(-0.197, min(0.197, v + w * L / 2))
            vl = max(-0.197, min(0.197, v - w * L / 2))
            v_real, w_real = (vr + vl) / 2, (vr - vl) / L
            pose[0] += v_real * math.cos(pose[2]) * DT
            pose[1] += v_real * math.sin(pose[2]) * DT
            pose[2] += w_real * DT
            hist.append(tuple(pose))
            hist.pop(0)
            t += DT
    return T, E, ET, WC, VC


def stats(T, E, ET, t_pert=None, WC=None, VC=None):
    n = len(E)
    out = {"moy": 1000 * sum(E) / n, "max": 1000 * max(E),
           "vraie_moy": 1000 * sum(ET) / n, "vraie_max": 1000 * max(ET)}
    if WC:
        out["rug_w"] = sum(abs(a - b) for a, b in zip(WC, WC[1:])) / (len(WC) - 1)
        out["rug_v"] = sum(abs(a - b) for a, b in zip(VC, VC[1:])) / (len(VC) - 1)
    if t_pert is not None:
        # erreur VRAIE maximale apres le debut de la perturbation, et temps pour rester < 15 mm apres le pic
        post = [(t, e) for t, e in zip(T, ET) if t >= t_pert]
        pk = max(post, key=lambda x: x[1])
        rec = next((t - pk[0] for t, e in post if t >= pk[0] and all(e2 < 0.015 for t2, e2 in post if t2 >= t)),
                   float("nan"))
        out["pic"] = 1000 * pk[1]
        out["rec"] = rec
    return out


def mean_stats(lst):
    keys = lst[0].keys()
    return {k: sum(s[k] for s in lst) / len(lst) for k in keys}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--k1", type=float, default=5.0, help="k1 angulaire (1/s)")
    ap.add_argument("--k2", type=float, default=1.0, help="k2 angulaire")
    ap.add_argument("--k1v", type=float, default=5.0)
    ap.add_argument("--k2v", type=float, default=1.0)
    ap.add_argument("--cmax-v", type=float, default=0.06)
    ap.add_argument("--cmax-w", type=float, default=0.30)
    ap.add_argument("--noise", type=float, default=0.05, help="bruit relatif supplementaire de la mesure de vitesse")
    ap.add_argument("--meas-eq", action="store_true", help="u_eq utilise la mesure y (article) au lieu de v_d")
    ap.add_argument("--pose-noise", type=float, default=0.0,
                    help="ecart-type du bruit de la pose /odom vue par le controleur (mm)")
    ap.add_argument("--dvd-tau", type=float, default=0.15, help="filtre de la derivee de la consigne (s)")
    ap.add_argument("--corr-tau", type=float, default=0.0, help="filtre passe-bas sur la correction u_r (s) ; 0 = aucun")
    ap.add_argument("--seeds", type=int, default=1, help="nombre de tirages du bruit de mesure (moyenne)")
    ap.add_argument("--variants", default="none,fntsm", help="variantes comparees, parmi " + ",".join(VARIANTS))
    ap.add_argument("--dob-tau", type=float, default=0.3, help="constante de temps du filtre Q de l'observateur (s)")
    ap.add_argument("--dob-hold", type=float, default=0.5, help="delai avant application de l'observateur (s)")
    ap.add_argument("--plant-k", type=float, default=1.0,
                    help="facteur sur les gains K de la PLANTE (le controleur garde le modele nominal)")
    ap.add_argument("--plant-td", type=float, default=0.0,
                    help="retard supplementaire (s) de la PLANTE (le controleur garde le modele nominal)")
    ap.add_argument("--scenarios", default=",".join(SCEN), help="scenarios, parmi " + ",".join(SCEN))
    p = ap.parse_args()
    traj = lambda: Circle(0, 0, 0, 0.3, 0.12)
    variants = [v.strip() for v in p.variants.split(",")]
    scen = [n.strip() for n in p.scenarios.split(",")]
    for v in variants:
        if v not in VARIANTS:
            raise SystemExit(f"variante inconnue : {v} (choix : {', '.join(VARIANTS)})")
    for n in scen:
        if n not in SCEN:
            raise SystemExit(f"scenario inconnu : {n} (choix : {', '.join(SCEN)})")
    print(f"boucle interne : k1={p.k1} k2={p.k2} (angulaire) ; k1v={p.k1v} k2v={p.k2v} (lineaire) ; "
          f"u_eq avec {'mesure y' if p.meas_eq else 'consigne v_d'} ; dob_tau={p.dob_tau} ; "
          f"filtres corr_tau={p.corr_tau} dvd_tau={p.dvd_tau} ; bruit de pose {p.pose_noise} mm ; "
          f"plante K x{p.plant_k}, retard +{p.plant_td} s ; {p.seeds} tirage(s) de bruit\n")
    res = {}
    for name in scen:
        pk = SCEN[name]
        t0 = pk.get("t0")
        for v in variants:
            runs = []
            for sd in range(1, p.seeds + 1):
                T, E, ET, WC, VC = simulate(traj, 40, v, pk, p, seed=sd)
                runs.append(stats(T, E, ET, t0, WC, VC))
            res[(name, v)] = mean_stats(runs)
    W = 19
    print(f"{'scenario':10s} | " + " | ".join(f"{v:^{W}s}" for v in variants))
    print(f"{'':10s} | " + " | ".join(f"{'log vraie vr.max':^{W}s}" for _ in variants))
    for name in scen:
        print(f"{name:10s} | " + " | ".join(
            f"{res[(name, v)]['moy']:5.1f} {res[(name, v)]['vraie_moy']:5.1f} {res[(name, v)]['vraie_max']:6.1f}"
            for v in variants))
    print("\n(erreurs en mm.  log = moyenne de l'erreur LOGGEE (pose /odom vieillie de 40 ms, celle que mesure "
          "le robot reel) ;\n vraie = moyenne de l'erreur reelle ; vr.max = maximum de l'erreur reelle)")
    print("\nrugosite de la commande (variation moyenne d'un pas au suivant), v (m/s) puis w (rad/s) :")
    print(f"{'scenario':10s} | " + " | ".join(f"{v:^{W}s}" for v in variants))
    for name in scen:
        print(f"{name:10s} | " + " | ".join(
            f"{res[(name, v)]['rug_v']:8.4f} {res[(name, v)]['rug_w']:8.4f} " for v in variants))


if __name__ == "__main__":
    main()
