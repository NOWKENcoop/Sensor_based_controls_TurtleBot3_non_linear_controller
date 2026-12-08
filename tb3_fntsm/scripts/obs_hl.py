#!/usr/bin/env python3
"""
obs_hl.py - ESTIMATEUR DE PERTURBATION HORS LIGNE (a partir du log), pour dater les poussees et les rafales
dans les essais SANS observateur (sans, fntsm), avec la meme definition que dans les essais avec observateur.

Principe (reproduit l'observateur AxisDOB de inner_loop.py, tel qu'il est lu le 08/12 sur le PC) :
    le modele d'un axe est un premier ordre avec retard pur :  ym' = (K * u(t - td) - ym) / tau
    d_brut = (y - moyenne_3_pas(ym)) / K        y = vitesse MESUREE (v_meas, w_meas), u = commande emise (v_cmd, w_cmd)
    d_est  = filtre passe-bas de constante dob_tau (0,3 s) de d_brut, borne a +/- d_max (0,06 m/s en v, 0,30 rad/s en w), nul avant 0,5 s
Une poussee, un souffle ou une charge font que la vitesse mesuree s'ecarte de ce que le modele predit : l'ecart apparait dans d_est.
Les parametres sont ceux de inner_loop.py (identification du 13/11) : K = 0,997 / 0,947 ; retard 0,11 / 0,04 s ; constante 0,06 / 0,09 s.

Ce que cet outil NE sait PAS faire :
  - il lit /odom : une force retenue par le sol (roues qui ne glissent pas) ne s'y voit pas ;
  - il confond une perturbation et une erreur du modele pendant une variation tres rapide de la commande (meme defaut que l'observateur
    embarque : constate le 08/12 a la fin du rattrapage d'un depart decale) ;
  - les conditions initiales de l'observateur embarque (reset) ne sont pas lues : les premieres secondes different un peu ;
  - validation sur les logs reels : voir  --valider  (correlation avec l'estimation embarquee des essais fntsm_dob).

Usage :
    python3 obs_hl.py --valider loin10_fntsm_dob_np.csv [autre.csv ...]     # compare a la colonne dh_w / dh_v du log
    python3 obs_hl.py essai.csv                                              # evenements ressentis (meme detecteur que analyse_retour --ressenti)
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

PARAM = {"v": dict(K=0.997, td=0.11, tau=0.06, dmax=0.06),       # identification du 13/11 (jumeau.py, inner_loop.py)
         "w": dict(K=0.947, td=0.04, tau=0.09, dmax=0.30)}
SUB = 10                                                         # sous-pas d'integration du modele par pas du noeud


def estimer_axe(u, y, K, td, tau, ts, q_tau=0.3, hold=0.5, dmax=None, ma=3, sub=SUB):
    """Estimation de la perturbation (meme unite que u et y) a chaque ligne du log. u[k] : commande emise au pas k ; y[k] : vitesse mesuree au pas k."""
    n = len(u)
    d = np.zeros(n)
    h = ts / sub
    a = 1.0 - math.exp(-h / tau)
    u0 = y[0] / K                                                # avant le debut : regime etabli a la vitesse mesuree
    ym = float(y[0])
    ymh = []
    dh = 0.0
    for k in range(n - 1):
        for i in range(sub):
            t_end = k * ts + (i + 1) * h
            j = int(math.floor((t_end - td) / ts - 1e-9))
            uj = u0 if j < 0 else u[min(j, k)]
            ym += a * (K * uj - ym)
        ymh.append(ym)
        if len(ymh) > ma:
            ymh.pop(0)
        d_raw = (y[k + 1] - sum(ymh) / len(ymh)) / K
        dh += ts / (q_tau + ts) * (d_raw - dh)
        if dmax is not None:
            dh = max(-dmax, min(dmax, dh))
        d[k + 1] = 0.0 if (k + 1) * ts < hold else dh
    return d


def estimer_log(t, vc, wc, vm, wm, dob_tau=0.3):
    """(dh_v, dh_w) hors ligne. t en s ; commandes et mesures de la phase de suivi."""
    ts = float(np.median(np.diff(t)))
    return (estimer_axe(vc, vm, PARAM["v"]["K"], PARAM["v"]["td"], PARAM["v"]["tau"], ts, dob_tau, dmax=PARAM["v"]["dmax"]),
            estimer_axe(wc, wm, PARAM["w"]["K"], PARAM["w"]["td"], PARAM["w"]["tau"], ts, dob_tau, dmax=PARAM["w"]["dmax"]))


def lire_log(path):
    """t (depuis le debut du suivi), v_cmd, w_cmd, v_meas, w_meas, et dh_v, dh_w embarques (None si absents)."""
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "TRACK"]
    if len(rows) < 100:
        raise SystemExit(f"{path} : seulement {len(rows)} lignes de suivi")
    if "v_meas" not in rows[0] or "w_meas" not in rows[0]:
        raise SystemExit(f"{path} : colonnes v_meas / w_meas absentes (lancer le noeud avec log_extra:=true)")
    f = lambda k: np.array([float(r[k]) for r in rows])
    t = f("t")
    emb = (f("dh_v"), f("dh_w")) if "dh_w" in rows[0] else None
    return t - t[0], f("v_cmd"), f("w_cmd"), f("v_meas"), f("w_meas"), emb


def corr(a, b):
    return float(np.corrcoef(a, b)[0, 1]) if a.std() > 1e-9 and b.std() > 1e-9 else float("nan")


def valider(path, depuis=6.0):
    """Compare l'estimation hors ligne a dh_v / dh_w du log. Verdict sur t > depuis (apres le rattrapage d'un depart decale, ou l'observateur
    embarque reagit a la variation rapide de la commande) ET seulement sur un axe ou le signal embarque est assez fort pour etre compare."""
    t, vc, wc, vm, wm, emb = lire_log(path)
    if emb is None:
        raise SystemExit(f"{path} : pas de colonnes dh_v / dh_w (essai sans observateur) : rien a comparer")
    hv, hw = estimer_log(t, vc, wc, vm, wm)
    print(f"\n{os.path.basename(path)} : estimation HORS LIGNE comparee a l'estimation EMBARQUEE (essai avec observateur)")
    juge, bon = 0, True
    for nom, hl, em, sig in (("w (rad/s)", hw, emb[1], 0.03), ("v (m/s)", hv, emb[0], 0.006)):
        m = t > depuis
        a, b = hl[m], em[m]
        if b.std() < sig:
            print(f"  axe {nom:10s} apres {depuis:.0f} s : signal embarque trop faible (ecart-type {b.std():.4f} < {sig}) : non juge (rien a retrouver : pas de perturbation sur cet axe)")
            continue
        meilleur = None
        for lag in range(-4, 5):                                 # decalage en pas du noeud
            aa = a[max(0, lag):len(a) + min(0, lag)]
            bb = b[max(0, -lag):len(b) - max(0, lag)]
            c = corr(aa, bb)
            if meilleur is None or (c == c and c > meilleur[1]):
                meilleur = (lag, c)
        c0 = corr(a, b)
        rmse = float(np.sqrt(np.mean((a - b) ** 2)))
        print(f"  axe {nom:10s} apres {depuis:.0f} s : correlation {c0:+.3f} (meilleure {meilleur[1]:+.3f} a {meilleur[0]:+d} pas) | ecart quadratique moyen {rmse:.4f} | "
              f"pics hors ligne / embarque {np.abs(a).max():.3f} / {np.abs(b).max():.3f}")
        juge += 1
        bon = bon and (c0 == c0 and c0 > 0.9)
    m = (t > 1.5) & (t <= depuis)
    if m.any():
        print(f"  rattrapage ({1.5:.1f} a {depuis:.0f} s), pour information, non juge : |dh_w| max hors ligne {np.abs(hw[m]).max():.3f} / embarque {np.abs(emb[1][m]).max():.3f} rad/s ; "
              f"|dh_v| max {np.abs(hv[m]).max():.3f} / {np.abs(emb[0][m]).max():.3f} m/s")
    if juge == 0:
        print("  -> RIEN A JUGER : aucune perturbation dans ce log apres le rattrapage. Prendre un essai avec poussees (ex. loin10_fntsm_dob_a.csv).")
    else:
        print("  -> " + ("BON ACCORD (correlation > 0,9 sur chaque axe juge) : l'estimateur hors ligne peut dater les poussees des essais sans observateur."
                         if bon else "ACCORD INSUFFISANT : ne pas s'y fier tel quel pour dater les poussees ; me communiquer cette sortie."))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--valider", action="store_true", help="compare a dh_v / dh_w du log (essai avec observateur)")
    ap.add_argument("--depuis", type=float, default=6.0, help="avec --valider : instant (s de suivi) a partir duquel l'accord est juge ; defaut 6")
    ap.add_argument("--seuil-w", type=float, default=0.15)
    ap.add_argument("--seuil-v", type=float, default=0.03)
    ap.add_argument("--base", type=float, nargs=2, default=[6.0, 11.0], metavar=("T0", "T1"),
                    help="fenetre (s de suivi) de mesure du bruit de fond, sans poussee ; defaut 6 11")
    a = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)
    for path in a.logs:
        if a.valider:
            valider(path, a.depuis)
            continue
        from analyse_retour import evenements_ressentis, vir
        t, vc, wc, vm, wm, _ = lire_log(path)
        hv, hw = estimer_log(t, vc, wc, vm, wm)
        evs, sv, sw, bruit = evenements_ressentis(t, hv, hw, a.seuil_v, a.seuil_w, 0.5, 1.0, a.base[1], a.base[0])
        print(f"\n{os.path.basename(path)} : perturbations ressenties (estimateur hors ligne ; bruit {vir(a.base[0], 0)} a {vir(a.base[1], 0)} s : "
              f"mediane {vir(bruit[0], 3)}, max {vir(bruit[1], 3)} rad/s ; seuil {vir(sw, 2)} rad/s)")
        for k, (deb, fin) in enumerate(evs, 1):
            print(f"  {k}: {vir(deb)} a {vir(fin)} s")
        if not evs:
            print("  aucune")


if __name__ == "__main__":
    main()
