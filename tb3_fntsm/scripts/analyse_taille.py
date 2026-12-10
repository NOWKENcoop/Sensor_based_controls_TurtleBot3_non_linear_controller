#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
analyse_taille.py - EFFET DE LA TAILLE DE LA TRAJECTOIRE SUR LA CORRECTION DE L'ECART APRES UN CHOC.

Remarque de l'encadrant : sur la petite trajectoire, on ne pouvait pas bien estimer la correction de l'erreur ni la perturbation
appliquee. On compare donc, pour chaque forme (cercle, huit) et chaque configuration, les chocs logiciels de +1,0 rad/s
(1 s toutes les 4 s) sur la petite trajectoire (echelle 1, depart sur la trajectoire, cas chocs_fort, premier choc a 5 s)
et sur la grande (echelle 2, depart eloigne, cas loin10_chocs, premier choc a 12 s, apres le rattrapage).

Pour chaque choc : ecart a la trajectoire (courbe, mm, meme definition que figures_presentation.py) ;
  pic        = maximum de l'ecart dans les 4 s qui suivent le debut du choc ;
  retour     = temps entre le debut du choc et le premier instant, apres le pic, ou l'ecart repasse sous le seuil (10 mm par defaut) ;
               absent si l'ecart ne repasse pas sous le seuil avant le choc suivant ;
  avant      = ecart moyen dans la seconde qui precede le choc.
Figure : ecart moyen en fonction du temps depuis le debut du choc (moyenne sur tous les chocs et tous les essais),
trait plein = grande trajectoire, tirets = petite trajectoire, un panneau par forme.

Usage (depuis ~/projet_fntsm/src/tb3_fntsm/scripts ; source ~/projet_fntsm/env.sh)
  python3 analyse_taille.py --petit demo_cercle demo_huit --grand v2_cercle v2_huit
  python3 analyse_taille.py --petit demo_cercle demo_huit --grand v2_cercle v2_huit --sortie figures_taille --langues fr en
Sorties : tableau imprime, <sortie>/taille_chocs.csv, <sortie>/fig_taille_<langue>.png
"""
import argparse
import csv
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import figures_presentation as FP  # noqa: E402

CFG_ORDER = ["sans", "fntsm", "fntsm_dob"]
NOMS = {"fr": {"sans": "sans boucle interne", "fntsm": "FNTSM", "fntsm_dob": "FNTSM + observateur"},
        "en": {"sans": "no inner loop", "fntsm": "FNTSM", "fntsm_dob": "FNTSM and observer"}}
TXT = {
    "fr": dict(titre="Correction de l'écart après un choc selon la taille de la trajectoire",
               sous="écart à la trajectoire (mm) en fonction du temps depuis le début du choc de +1,0 rad/s · moyenne sur tous les chocs et tous les essais",
               cercle="Cercle", huit="Huit", x="temps depuis le début du choc (s)", y="écart à la trajectoire (mm)", choc="choc (1 s)",
               grand="trajectoire taille {e:g}, départ éloigné (trait plein)", petit="trajectoire taille {e:g}, départ sur la trajectoire (tirets)",
               src="Source : logs du robot réel, odométrie /odom. Chocs appliqués par le nœud sur la commande envoyée."),
    "en": dict(titre="Correction of the error after a shock, for two sizes of the trajectory",
               sous="distance to the trajectory (mm) against the time since the start of the +1.0 rad/s shock · mean over all shocks and all runs",
               cercle="Circle", huit="Figure-eight", x="time since the start of the shock (s)", y="distance to the trajectory (mm)", choc="shock (1 s)",
               grand="trajectory of size {e:g}, start away from the path (solid)", petit="trajectory of size {e:g}, start on the path (dashed)",
               src="Source: real robot logs, /odom odometry. Shocks are applied by the node on the command that is sent."),
}


def lire_echelle(d):
    f = os.path.join(d, "echelle.txt")
    try:
        return float(open(f).read().strip().replace(",", ".")) if os.path.exists(f) else 1.0
    except ValueError:
        return 1.0


def lire_forme(d):
    f = os.path.join(d, "forme.txt")
    if os.path.exists(f):
        s = open(f).read().split()
        if s:
            return s[0]
    return "huit" if "huit" in os.path.basename(os.path.normpath(d)) else "cercle"


def essais_du_cas(dossier, cas):
    motif = re.compile(r"^" + re.escape(cas) + r"__(?P<cfg>sans|fntsm|fntsm_dob)__(?P<rep>\d+)\.csv$")
    out = {}
    for f in sorted(os.listdir(dossier)):
        m = motif.match(f)
        if m:
            out.setdefault(m["cfg"], []).append(os.path.join(dossier, f))
    return out


def chocs_d_un_essai(path, cas, seuil, tau):
    """Liste des chocs d'un essai : dict(pic, t_pic, retour, avant, courbe sur la grille tau)."""
    S = FP.charger(path, cas)
    t, e = np.asarray(S["t"], float), np.asarray(S["e"], float)
    per = FP.SOFT[cas][1]
    res = []
    for (s0, s1) in S["bandes"]:
        if t[-1] < s0 + 3.0:                                        # fenetre tronquee par la fin de l'essai
            continue
        fin = min(s0 + per, t[-1])
        m = (t >= s0) & (t < fin)
        if m.sum() < 5:
            continue
        i_pic = int(np.argmax(np.where(m, e, -1.0)))
        t_pic = t[i_pic] - s0
        retour = float("nan")
        for i in range(i_pic, len(t)):
            if t[i] >= fin:
                break
            if e[i] < seuil:
                retour = t[i] - s0
                break
        av = (t >= s0 - 1.0) & (t < s0)
        avant = float(e[av].mean()) if av.any() else float("nan")
        courbe = np.interp(s0 + tau, t, e, left=np.nan, right=np.nan)
        res.append(dict(pic=float(e[i_pic]), t_pic=float(t_pic), retour=retour, avant=avant, courbe=courbe))
    return res


def analyser(dossiers, cas, taille_attendue, seuil, tau):
    """{(forme, cfg): dict(echelle, n_essais, chocs=[...])}"""
    out = {}
    for d in dossiers:
        forme, ech = lire_forme(d), lire_echelle(d)
        essais = essais_du_cas(d, cas)
        if not essais:
            print(f"!! {d} : aucun essai du cas {cas}")
            continue
        for cfg, paths in essais.items():
            L = []
            for p in paths:
                try:
                    L += chocs_d_un_essai(p, cas, seuil, tau)
                except Exception as ex:                              # noqa: BLE001
                    print(f"!! {p} ignore : {type(ex).__name__}: {ex}")
            out[(forme, cfg)] = dict(echelle=ech, n_essais=len(paths), chocs=L)
    return out


def stats(L):
    pics = np.array([c["pic"] for c in L])
    ret = np.array([c["retour"] for c in L])
    av = np.array([c["avant"] for c in L])
    ok = ~np.isnan(ret)
    return dict(n_chocs=len(L), pic_moy=float(pics.mean()) if len(L) else float("nan"),
                pic_sd=float(pics.std(ddof=1)) if len(L) > 1 else float("nan"),
                pic_max=float(pics.max()) if len(L) else float("nan"),
                avant=float(np.nanmean(av)) if len(L) else float("nan"),
                retour_moy=float(ret[ok].mean()) if ok.any() else float("nan"),
                frac_retour=float(ok.mean()) if len(L) else float("nan"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--petit", nargs="+", required=True, help="dossiers de la petite trajectoire (echelle 1)")
    ap.add_argument("--grand", nargs="+", required=True, help="dossiers de la grande trajectoire (echelle 2)")
    ap.add_argument("--cas-petit", default="chocs_fort")
    ap.add_argument("--cas-grand", default="loin10_chocs")
    ap.add_argument("--seuil", type=float, default=10.0, help="seuil de retour sur la trajectoire (mm)")
    ap.add_argument("--sortie", default="figures_taille")
    ap.add_argument("--langues", nargs="+", default=["fr", "en"], choices=["fr", "en"])
    a = ap.parse_args()
    for c in (a.cas_petit, a.cas_grand):
        if c not in FP.SOFT:
            sys.exit(f"cas inconnu de figures_presentation.SOFT : {c}")

    tau = np.arange(-1.0, 4.0 + 1e-9, 0.05)
    P = analyser(a.petit, a.cas_petit, 1.0, a.seuil, tau)
    G = analyser(a.grand, a.cas_grand, 2.0, a.seuil, tau)
    os.makedirs(a.sortie, exist_ok=True)

    lignes = []
    print(f"\nCHOCS : pic de l'ecart (mm), retour sous {a.seuil:g} mm (s depuis le debut du choc), ecart la seconde avant le choc")
    print(f"{'forme':<7}{'taille':>7}{'config':>11}{'essais':>7}{'chocs':>6}{'pic moy':>9}{'ecart-type':>11}{'pic max':>9}{'avant':>7}{'retour (s)':>11}{'% retour':>9}")
    for forme in ("cercle", "huit"):
        for nom, D in (("petit", P), ("grand", G)):
            for cfg in CFG_ORDER:
                v = D.get((forme, cfg))
                if not v or not v["chocs"]:
                    continue
                s = stats(v["chocs"])
                lignes.append(dict(forme=forme, taille=v["echelle"], config=cfg, essais=v["n_essais"], chocs=s["n_chocs"],
                                   pic_moyen_mm=round(s["pic_moy"], 1), pic_ecart_type_mm=round(s["pic_sd"], 1) if not math.isnan(s["pic_sd"]) else "",
                                   pic_max_mm=round(s["pic_max"], 1), avant_mm=round(s["avant"], 1),
                                   retour_moyen_s=round(s["retour_moy"], 2) if not math.isnan(s["retour_moy"]) else "",
                                   part_retour=round(s["frac_retour"], 2)))
                print(f"{forme:<7}{v['echelle']:>7g}{cfg:>11}{v['n_essais']:>7}{s['n_chocs']:>6}{s['pic_moy']:>9.1f}"
                      f"{(s['pic_sd'] if not math.isnan(s['pic_sd']) else 0):>11.1f}{s['pic_max']:>9.1f}{s['avant']:>7.1f}"
                      f"{s['retour_moy']:>11.2f}{100 * s['frac_retour']:>8.0f}%")
    if not lignes:
        sys.exit("aucun choc trouve")
    with open(os.path.join(a.sortie, "taille_chocs.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(lignes[0].keys()))
        w.writeheader()
        w.writerows(lignes)
    print("\nfichier :", os.path.join(a.sortie, "taille_chocs.csv"))

    plt = FP.plt_setup()
    for lang in a.langues:
        FP.LANG = lang
        T = TXT[lang]
        fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.4), sharey=True)
        fig.subplots_adjust(left=0.07, right=0.985, top=0.80, bottom=0.30, wspace=0.06)
        for ax, forme in zip(axes, ("cercle", "huit")):
            ax.axvspan(0.0, 1.0, color="#d9d9d9", alpha=0.5, lw=0)
            for cfg in CFG_ORDER:
                for D, ls, lw in ((P, (0, (5, 3)), 1.5), (G, "-", 1.8)):
                    v = D.get((forme, cfg))
                    if not v or not v["chocs"]:
                        continue
                    M = np.vstack([c["courbe"] for c in v["chocs"]])
                    ax.plot(tau, np.nanmean(M, axis=0), color=FP.COUL[cfg], ls=ls, lw=lw)
            ax.axhline(a.seuil, color="#888888", lw=0.8, ls=":")
            ax.set_title(T[forme], loc="left", fontsize=12, fontweight="bold")
            ax.set_xlabel(T["x"])
            ax.set_xlim(tau[0], tau[-1])
            ax.grid(color="#e6e6e6", lw=0.7)
            ax.set_axisbelow(True)
            ax.text(0.5, 0.97, T["choc"], ha="center", va="top", fontsize=8.5, color="#555555", transform=ax.get_xaxis_transform())
        axes[0].set_ylabel(T["y"])
        ech_p = next((v["echelle"] for v in P.values()), 1.0)
        ech_g = next((v["echelle"] for v in G.values()), 2.0)
        from matplotlib.lines import Line2D
        h = [Line2D([], [], color=FP.COUL[c], lw=3) for c in CFG_ORDER]
        h += [Line2D([], [], color="#333333", lw=1.8), Line2D([], [], color="#333333", lw=1.5, ls=(0, (5, 3)))]
        lab = [NOMS[lang][c] for c in CFG_ORDER] + [T["grand"].format(e=ech_g), T["petit"].format(e=ech_p)]
        fig.legend(h, lab, loc="lower center", ncol=3, frameon=False, fontsize=9.5, bbox_to_anchor=(0.5, 0.045))
        FP.en_tete(fig, T["titre"], T["sous"])
        FP.pied(fig, T["src"])
        dest = os.path.join(a.sortie, f"fig_taille_{lang}.png")
        fig.savefig(dest, dpi=150)
        plt.close(fig)
        print("figure :", dest)


if __name__ == "__main__":
    main()
