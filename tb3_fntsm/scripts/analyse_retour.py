#!/usr/bin/env python3
"""analyse_retour.py - le robot REVIENT-IL sur la trajectoire entre deux perturbations ?

Pour chaque essai (log CSV du noeud, avec perturbations repetees : chocs_moy, chocs_fort, rafales_w ...), mesure
l'ecart de la TRACE a la TRAJECTOIRE (ce que l'on voit dans RViz : distance de la position du robot a la ligne bleue,
pas l'erreur par rapport au point de reference qui avance) et, apres CHAQUE choc :
  - le pic de l'ecart (pendant le choc et apres) ;
  - l'ecart 0,5 s avant le choc suivant (si le robot est revenu, il est proche de 0) ;
  - le temps de retour : duree entre la fin du choc et l'instant a partir duquel l'ecart RESTE sous le seuil (10 mm par defaut)
    jusqu'au choc suivant ; « non » si le robot n'est pas revenu (et reste revenu) avant le choc suivant.
    Un simple passage de la trace par la ligne (le robot la traverse en s'en eloignant, surtout au croisement du huit)
    n'est PAS un retour (corrige le 03/12 : la premiere version comptait le premier passage sous le seuil).

Usage (depuis le dossier des scripts) :
  python3 analyse_retour.py essai.csv
  python3 analyse_retour.py fort_cercle_avec.csv g100_fort_cercle_avec.csv --etiquettes "ky 30 / kphi 6" "ky 100 / kphi 15" --fig retour.png
Options : --t0 5.0 --periode 4.0 --duree-choc 1.0 (horaire des chocs : celui de chocs_moy / chocs_fort / souffle_rafales),
          --seuil 10.0 (mm), --fig FICHIER.png, --sans-tableau (resume seulement).
Pour un autre horaire, par exemple rafales_w : --periode 5.0 --duree-choc 1.5 ;  pour le huit, rien a changer.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np


def vir(x, nd=1):
    """Nombre au format francais (virgule) ; « - » si absent."""
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return "-"
    return f"{x:.{nd}f}".replace(".", ",")


def lire(path):
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "TRACK"]
    if len(rows) < 100:
        raise SystemExit(f"{path} : seulement {len(rows)} lignes de suivi (essai interrompu ?)")
    t = np.array([float(r["t"]) for r in rows])
    t = t - t[0]
    P = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    R = np.array([[float(r["xr"]), float(r["yr"])] for r in rows])
    return t, P, R


def ecart_trace(P, R):
    """Distance (mm) de chaque position du robot a la polyligne des points de reference (la trajectoire)."""
    A, B = R[:-1], R[1:]
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    out = np.empty(len(P))
    for i0 in range(0, len(P), 256):
        q = P[i0:i0 + 256][:, None, :]                              # (n, 1, 2)
        s = np.clip(((q - A[None]) * AB[None]).sum(2) / L2[None], 0.0, 1.0)
        proj = A[None] + s[..., None] * AB[None]
        out[i0:i0 + 256] = np.sqrt(((q - proj) ** 2).sum(2)).min(1)
    return 1000.0 * out


def chocs(t, d, t0, periode, duree, seuil):
    """Une ligne par choc complet : (numero, debut, pic, ecart avant le suivant, temps de retour ou None, intervalle_complet).
    intervalle_complet = False pour un choc trop proche de la fin de l'essai pour laisser une periode entiere de retour
    (le dernier) : il est affiche mais n'entre pas dans le resume.
    Retour = apres le DERNIER instant ou l'ecart est >= seuil dans l'intervalle [fin du choc, choc suivant[ ; 0 s si l'ecart
    ne depasse jamais le seuil apres le choc ; None si l'ecart est encore >= seuil a la derniere mesure."""
    fin = t[-1]
    out = []
    k = 0
    while t0 + k * periode + duree <= fin:
        deb = t0 + k * periode
        end = deb + duree
        suivant = min(deb + periode, fin)
        m = (t >= deb) & (t < suivant)
        pic = float(d[m].max())
        pre = (t >= suivant - 0.5) & (t <= suivant)
        avant = float(d[pre].mean())
        w = np.where((t >= end) & (t < suivant))[0]
        haut = w[d[w] >= seuil]                                 # mesures encore au-dessus du seuil apres le choc
        if len(haut) == 0:
            retour = 0.0
        elif haut[-1] == w[-1]:
            retour = None                                       # encore au-dessus a la derniere mesure : pas revenu
        else:
            retour = float(t[haut[-1] + 1] - end)               # a partir de la, l'ecart reste sous le seuil
        out.append((k + 1, deb, pic, avant, retour, deb + periode <= fin + 1e-9))
        k += 1
    return out


def resume(lignes):
    lignes = [l for l in lignes if l[5]]
    pics = [l[2] for l in lignes]
    avant = [l[3] for l in lignes]
    ret = [l[4] for l in lignes if l[4] is not None]
    return dict(n=len(lignes), pic=float(np.mean(pics)), avant=float(np.mean(avant)), revenus=len(ret),
                retour=float(np.mean(ret)) if ret else None)


def figure(series, t0, periode, duree, seuil, chemin):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ENC, ENC2, GRILLE, BANDE = "#0b0b0b", "#52514e", "#e3e2dd", "#eceae6"
    COUL = ["#2a78d6", "#eb6834", "#1baf7a"]                      # bleu, orange, aqua (palette validee, ordre fixe)
    fig, ax = plt.subplots(figsize=(10, 4.2), dpi=160)
    fig.patch.set_facecolor("#fcfcfb"); ax.set_facecolor("#fcfcfb")
    tmax = max(s[1][-1] for s in series)
    k = 0
    while t0 + k * periode < tmax:
        ax.axvspan(t0 + k * periode, min(t0 + k * periode + duree, tmax), color=BANDE, lw=0, zorder=0)
        k += 1
    ax.axhline(seuil, color=ENC2, lw=0.8, ls=(0, (4, 3)), zorder=1)
    ax.text(0.2, seuil, f"seuil {vir(seuil, 0)} mm", va="bottom", ha="left", fontsize=8, color=ENC2)     # a gauche : avant le 1er choc, rien d'autre ici
    for i, (nom, t, d) in enumerate(series[:3]):
        ax.plot(t, d, color=COUL[i], lw=1.6, label=nom, zorder=3, solid_capstyle="round")
    ax.set_xlim(0, tmax); ax.set_ylim(bottom=0)
    ax.set_xlabel("temps de suivi (s) ; bandes grises : chocs", color=ENC2, fontsize=9)
    ax.set_ylabel("écart de la trace à la trajectoire (mm)", color=ENC2, fontsize=9)
    ax.set_title("Retour sur la trajectoire entre les chocs", loc="left", fontsize=11, color=ENC, fontweight="bold")
    ax.grid(axis="y", color=GRILLE, lw=0.7); ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color("#c9c8c2")
    ax.tick_params(colors=ENC2, labelsize=8.5)
    if len(series) > 1:
        ax.legend(frameon=False, fontsize=9, loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=len(series[:3]), labelcolor=ENC)
    fig.tight_layout()
    fig.savefig(chemin, facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", help="logs CSV du noeud (log_extra non necessaire)")
    ap.add_argument("--etiquettes", nargs="*", help="un nom par log (defaut : le nom du fichier)")
    ap.add_argument("--t0", type=float, default=5.0, help="debut du 1er choc (s de suivi), defaut 5,0")
    ap.add_argument("--periode", type=float, default=4.0, help="periode des chocs (s), defaut 4,0")
    ap.add_argument("--duree-choc", type=float, default=1.0, help="duree d'un choc (s), defaut 1,0")
    ap.add_argument("--seuil", type=float, default=10.0, help="seuil de retour sur la trajectoire (mm), defaut 10")
    ap.add_argument("--fig", help="ecrit une figure PNG (3 essais au plus)")
    ap.add_argument("--sans-tableau", action="store_true", help="resume seulement")
    a = ap.parse_args()
    noms = a.etiquettes if a.etiquettes else [os.path.basename(p) for p in a.logs]
    if len(noms) != len(a.logs):
        raise SystemExit("--etiquettes : autant de noms que de logs")
    series, res = [], []
    for path, nom in zip(a.logs, noms):
        t, P, R = lire(path)
        d = ecart_trace(P, R)
        m = t >= a.t0
        L = chocs(t, d, a.t0, a.periode, a.duree_choc, a.seuil)
        if not L:
            raise SystemExit(f"{path} : aucun choc complet apres {a.t0} s (essai trop court ou mauvais horaire ?)")
        series.append((nom, t, d))
        res.append((nom, float(d[m].mean()), float(d[m].max()), resume(L), L))
        if not a.sans_tableau:
            print(f"\n{nom}  ({os.path.basename(path)}) : {len(L)} chocs de {vir(a.duree_choc)} s toutes les {vir(a.periode)} s")
            print(f"  choc  debut(s)  pic(mm)  avant_le_suivant(mm)  reste<{vir(a.seuil, 0)}mm_apres(s)")
            for (n, deb, pic, avant, ret, ok) in L:
                print(f"  {n:4d}  {vir(deb):>7}  {vir(pic):>7}  {vir(avant):>20}  {vir(ret) if ret is not None else 'non':>15}"
                      + ("" if ok else "   (fin d'essai : pas de choc suivant, non compte)"))
    print("\nRESUME (ecart de la trace a la trajectoire, apres 5 s de suivi)")
    print(f"{'essai':34s} {'moyen':>6} {'max':>6} | {'pic moyen':>9} {'avant suivant':>13} {'revenus':>8} {'retour moyen':>12}")
    for nom, dm, dx, r, _ in res:
        print(f"{nom[:34]:34s} {vir(dm):>6} {vir(dx):>6} | {vir(r['pic']):>9} {vir(r['avant']):>13} {str(r['revenus']) + '/' + str(r['n']):>8} "
              f"{(vir(r['retour']) + ' s') if r['retour'] is not None else '-':>12}")
    print("(mm ; « revenus » = chocs apres lesquels l'ecart repasse sous le seuil et y RESTE jusqu'au choc suivant ; « avant suivant » = ecart moyen sur les 0,5 s qui precedent le choc suivant ;")
    print(" le dernier choc, trop pres de la fin de l'essai pour laisser une periode entiere de retour, n'est pas compte)")
    if a.fig:
        figure(series, a.t0, a.periode, a.duree_choc, a.seuil, a.fig)
        print("figure :", a.fig)


if __name__ == "__main__":
    main()
