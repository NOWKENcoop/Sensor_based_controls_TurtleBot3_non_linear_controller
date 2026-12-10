#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
figures_presentation.py - FIGURES POUR LA PRESENTATION, en FRANCAIS et en ANGLAIS (deux fichiers par figure : _fr.png et _en.png),
a partir des logs REELS du robot, + les tableaux de chiffres en CSV (donnees_*.csv) pour les reprendre dans un tableur.

Entrees : des dossiers d'essais au format de run_campagne.sh  <cas>__<config>__<bloc>.csv  (cas : nominal, chocs_fort, souffle_rafales,
loin10, loin10_pousse, loin10_souffle ...; config : sans, fntsm, fntsm_dob ...), avec log_extra:=true (colonnes v_meas, w_meas, wd...).
Un dossier = une forme (forme.txt : cercle ou huit).

Figures produites (pour chaque dossier / chaque cas present ; les configurations absentes sont simplement omises) :
  fig_<dossier>_<cas>_<langue>.png           vue de dessus (trajectoire de reference et traces) + ecart a la trajectoire en fonction du temps,
                                             une ligne par configuration, perturbations en bandes grises (appliquees : horaire du noeud ;
                                             physiques : celles que le robot a RESSENTIES, estimees sur le log par obs_hl.py)
  fig_<dossier>_<cas>_observateur_<langue>.png   (si FNTSM + observateur et une perturbation) perturbation estimee et ecart qui en resulte
  fig_<dossier>_synthese_<langue>.png        ecart moyen et ecart maximal par cas et par configuration
  fig_<dossier>_depart_<langue>.png          (si le cas loin10 est present) rejoindre la trajectoire depuis un depart decale de 10 cm
  fig_serie_<langue>.png                     (avec --serie <dossier de la serie loin10 / loin10_pousse>) resultats de la serie repetee
  donnees_<dossier>.csv, donnees_serie.csv   les chiffres tracés

Usage (chaque terminal : source ~/projet_fntsm/env.sh ; cd ~/projet_fntsm/src/tb3_fntsm/scripts)
  python3 figures_presentation.py --dossier demo_cercle demo_huit --serie campagne_loin
  python3 figures_presentation.py --dossier demo_huit --langues fr            # une seule langue
  python3 figures_presentation.py --serie campagne_loin --sortie figs_serie
Ecart = distance de la POSITION du robot (odometrie /odom) a la trajectoire de reference, en mm. Une force reprise par l'adhesion des
roues n'y apparait pas : c'est ce que le robot croit. Les couleurs sont fixes pour toute la presentation :
bleu = sans boucle interne, orange = FNTSM, vert = FNTSM + observateur.
"""
import argparse
import csv
import glob
import math
import os
import re
import sys
import textwrap
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from analyse_depart import analyser, calculer_serie, lire_depart  # noqa: E402
import analyse_campagne as AC  # noqa: E402

# ----------------------------------------------------------------------------------------------------------------- style
CFG = ["sans", "ff", "fntsm", "dob", "fntsm_dob"]
COUL = {"sans": "#2a78d6", "fntsm": "#eb6834", "fntsm_dob": "#1baf7a", "ff": "#8a6fd1", "dob": "#c9a227"}   # couleur = configuration, partout
MARQ = {"sans": "o", "fntsm": "s", "fntsm_dob": "^", "ff": "D", "dob": "v"}
INK, INK2, GRILLE, AXE, REF, BANDE = "#0b0b0b", "#52514e", "#e3e2dd", "#c9c8c2", "#8a8984", "#ebeae5"

TXT = {
    "fr": dict(
        sans="Sans boucle interne", fntsm="FNTSM", fntsm_dob="FNTSM + observateur", ff="Inversion seule", dob="Observateur seul",
        cercle="Cercle", huit="Huit", ref="Trajectoire de référence", x="x (cm)", y="y (cm)", t="temps de suivi (s)",
        ecart="écart à la trajectoire (mm)", mm="mm", s="s", moy="moy.", max="max", apres="après", depart="départ",
        appl="perturbation appliquée", ress="perturbation ressentie par le robot (estimée)",
        vue="Vue de dessus", ecart_t="Écart à la trajectoire au cours du temps",
        src="Source : essais réels du robot, position /odom ; écart = distance de la position à la trajectoire de référence.",
        synthese="Synthèse par cas et par configuration", moy_t="Écart moyen (mm)", max_t="Écart maximal (mm)",
        seuil="seuil 10 mm", seuil_2l="seuil\n10 mm", sur_point="sur le point de référence à", dist_pt="distance au point de référence (mm)",
        dev="devant le robot (cm)", gau="à gauche du robot (cm)", dep_robot="départ du robot", dep_traj="début de la trajectoire",
        zoom="Vue de dessus, 6 premières secondes", rejoindre="Rejoindre la trajectoire depuis un départ décalé de 10 cm",
        obs_t="Ce que l'observateur estime, et l'écart qui en résulte", d_est="perturbation estimée (rad/s)",
        plafond="plafond de l'estimation", serie_t="Série répétée : départ décalé de 10 cm, avec et sans poussées au pied",
        sans_p="sans poussée", avec_p="avec poussées", moyenne="moyenne", fen_moy="Écart moyen pendant la fenêtre de perturbation (12 à 28 s)",
        pic_p="Plus grand écart après chaque poussée détectée", pic_y="écart maximal après une poussée (mm)", revenues="revenues sous 10 mm",
        n_blocs="blocs", poussees="poussées détectées", un_bloc="un point = un essai (un bloc)", un_pt="un point = une poussée détectée",
        essai="essai", pas_donnees="pas de données", gauche="à gauche", droite="à droite",
        src_sim="Source : simulation (jumeau numérique), pas des essais réels ; écart = distance de la position à la trajectoire de référence.", hors_echelle="rattrapage du départ décalé : jusqu'à {m} mm (hors échelle)",
        t_dix="temps pour rester sous 10 mm",
        obs_t2="Perturbation appliquée, perturbation estimée par l'observateur, et écart qui en résulte",
        d_pert="perturbation (rad/s)", l_appl="appliquée à la commande (commande envoyée − commande calculée)",
        l_dem="demandée : +{a} rad/s (avant la limite des roues)", l_est="estimée, bornée à ±0,30 rad/s (celle que la commande utilise)",
        l_brut="estimée avant le plafond (recalculée depuis le log)", l_est_seule="estimée, bornée à ±0,30 rad/s",
        moy_chocs="Moyenne pendant les chocs : appliquée {a} rad/s, estimée bornée {e} rad/s, estimée avant plafond {r} rad/s.",
        note_obs="La perturbation appliquée et l'estimation sont dans la même unité (rad/s sur la vitesse angulaire demandée). Poussées et souffleur : la perturbation appliquée n'est pas mesurée."),
    "en": dict(
        sans="No inner loop", fntsm="FNTSM", fntsm_dob="FNTSM + observer", ff="Inversion only", dob="Observer only",
        cercle="Circle", huit="Figure-eight", ref="Reference trajectory", x="x (cm)", y="y (cm)", t="tracking time (s)",
        ecart="distance from the trajectory (mm)", mm="mm", s="s", moy="mean", max="max", apres="after", depart="start",
        appl="applied disturbance", ress="disturbance felt by the robot (estimated)",
        vue="Top view", ecart_t="Distance from the trajectory over time",
        src="Source: real robot runs, /odom position; error = distance from the position to the reference trajectory.",
        synthese="Summary by case and by configuration", moy_t="Mean error (mm)", max_t="Peak error (mm)",
        seuil="10 mm threshold", seuil_2l="10 mm\nthreshold", sur_point="on the reference point at", dist_pt="distance to the reference point (mm)",
        dev="ahead of the robot (cm)", gau="to the left of the robot (cm)", dep_robot="robot start", dep_traj="trajectory start",
        zoom="Top view, first 6 seconds", rejoindre="Reaching the trajectory from a 10 cm start offset",
        obs_t="What the observer estimates, and the resulting error", d_est="estimated disturbance (rad/s)",
        plafond="estimate cap", serie_t="Repeated series: 10 cm start offset, with and without foot pushes",
        sans_p="no push", avec_p="with pushes", moyenne="mean", fen_moy="Mean error during the disturbance window (12 to 28 s)",
        pic_p="Largest error after each detected push", pic_y="peak error after a push (mm)", revenues="back under 10 mm",
        n_blocs="blocks", poussees="pushes detected", un_bloc="one dot = one run (one block)", un_pt="one dot = one detected push",
        essai="run", pas_donnees="no data", gauche="left", droite="right",
        src_sim="Source: simulation (digital twin), not real runs; error = distance from the position to the reference trajectory.", hors_echelle="catching up from the start offset: up to {m} mm (off scale)",
        t_dix="time to stay under 10 mm",
        obs_t2="Applied disturbance, disturbance estimated by the observer, and the resulting error",
        d_pert="disturbance (rad/s)", l_appl="applied to the command (sent command − computed command)",
        l_dem="requested: +{a} rad/s (before the wheel limit)", l_est="estimated, capped at ±0.30 rad/s (the one the controller uses)",
        l_brut="estimated before the cap (recomputed from the log)", l_est_seule="estimated, capped at ±0.30 rad/s",
        moy_chocs="Mean during the shocks: applied {a} rad/s, capped estimate {e} rad/s, estimate before the cap {r} rad/s.",
        note_obs="The applied disturbance and the estimate share the same unit (rad/s on the commanded angular rate). Pushes and blower: the applied disturbance is not measured."),
}
CAS_TXT = {   # cas : (francais, anglais)
    "nominal": ("Sans perturbation", "No disturbance"),
    "chocs_fort": ("Chocs logiciels : +1,0 rad/s pendant 1 s, toutes les 4 s", "Software shocks: +1.0 rad/s for 1 s, every 4 s"),
    "chocs_moy": ("Chocs logiciels : +0,6 rad/s pendant 1 s, toutes les 4 s", "Software shocks: +0.6 rad/s for 1 s, every 4 s"),
    "chocs_w": ("Chocs logiciels : +0,3 rad/s pendant 0,4 s, toutes les 4 s", "Software shocks: +0.3 rad/s for 0.4 s, every 4 s"),
    "rafales_w": ("Rafales logicielles : +0,1 rad/s pendant 1,5 s, toutes les 5 s", "Software gusts: +0.1 rad/s for 1.5 s, every 5 s"),
    "souffle_rafales": ("Souffleur Makita : une rafale de 1 s toutes les 4 s", "Makita blower: a 1 s gust every 4 s"),
    "loin10": ("Départ décalé de 10 cm, sans perturbation", "10 cm start offset, no disturbance"),
    "loin10_chocs": ("Départ décalé de 10 cm et chocs logiciels : +1,0 rad/s pendant 1 s, toutes les 4 s dès 12 s", "10 cm start offset and software shocks: +1.0 rad/s for 1 s, every 4 s from 12 s"),
    "loin10_pousse": ("Départ décalé de 10 cm et poussées au pied", "10 cm start offset and foot pushes"),
    "souffle_libre": ("Souffleur Makita : rafales à des instants libres", "Makita blower: gusts at free, irregular times"),
    "loin10_souffle": ("Départ décalé de 10 cm et souffleur Makita (rafales libres)", "10 cm start offset and Makita blower (free gusts)"),
}
SOFT = {"chocs_fort": (5.0, 4.0, 1.0), "chocs_moy": (5.0, 4.0, 1.0), "chocs_w": (5.0, 4.0, 0.4), "rafales_w": (5.0, 5.0, 1.5),
        "loin10_chocs": (12.0, 4.0, 1.0)}   # perturbations APPLIQUEES (t0, periode, duree)
AMPL = {"chocs_fort": 1.0, "chocs_moy": 0.6, "chocs_w": 0.3, "rafales_w": 0.1, "loin10_chocs": 1.0}   # biais demande sur w (rad/s), comme run_campagne.sh
DETECT = {"souffle_rafales": ([1.0, 4.0], 4.5), "souffle_libre": ([1.0, 4.0], 4.5), "loin10_pousse": ([6.0, 11.0], 6.0), "loin10_souffle": ([6.0, 11.0], 6.0)}      # perturbations RESSENTIES : fenetre de bruit, debut du comptage

LANG = "fr"
SOURCE = "reel"


def T(k):
    if k == "src" and SOURCE == "sim":
        return TXT[LANG]["src_sim"]
    return TXT[LANG][k]


def nb(x, nd=1):
    if x is None or (isinstance(x, float) and (math.isnan(x) or math.isinf(x))):
        return "-"
    s = f"{x:.{nd}f}"
    return s.replace(".", ",") if LANG == "fr" else s


def lab_cfg(c):
    return TXT[LANG].get(c, c)


def lab_cas(c):
    return CAS_TXT.get(c, (c, c))[0 if LANG == "fr" else 1]


def plt_setup():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "DejaVu Sans", "axes.edgecolor": AXE, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                         "axes.spines.top": False, "axes.spines.right": False, "figure.facecolor": "white", "axes.facecolor": "white",
                         "savefig.facecolor": "white", "axes.unicode_minus": False})
    return plt


def style(ax, grille="y"):
    ax.tick_params(labelsize=9)
    if grille:
        ax.grid(axis=grille, color=GRILLE, lw=0.7)
        ax.set_axisbelow(True)


# -------------------------------------------------------------------------------------------------------------- donnees
def args_analyse(cas):
    base, _ = DETECT.get(cas, ([6.0, 11.0], 6.0))
    return SimpleNamespace(seuil=10.0, tenue=1.0, fenetre=10.0, base=list(base), seuil_w=0.15, seuil_v=0.03, hors_ligne=True)


BLOC = None        # --bloc N : sur les figures d'UN essai par configuration, montrer l'essai du bloc N (celui qui a ete filme), sinon le premier


def un_essai(paths):
    """Essai a montrer pour un (cas, configuration) : celui du bloc demande par --bloc, sinon le premier."""
    if BLOC is not None:
        for p in paths:
            m = re.search(r"__(\d+)\.csv$", p)
            if m and int(m.group(1)) == BLOC:
                return p
    return paths[0]


def decouvrir(dossier):
    motif = re.compile(r"^(?P<cas>[a-z0-9_]+?)__(?P<cfg>sans|ff|fntsm|dob|fntsm_dob)__(?P<rep>\d+)\.csv$")
    runs = {}
    for p in sorted(glob.glob(os.path.join(dossier, "*.csv"))):
        m = motif.match(os.path.basename(p))
        if m:
            runs.setdefault((m["cas"], m["cfg"]), []).append(p)
    forme = "cercle"
    f = os.path.join(dossier, "forme.txt")
    if os.path.exists(f):
        forme = open(f).read().strip() or "cercle"
    return runs, forme


def ecart_trace_local(P, R, t, fen=3.0):
    """Distance (mm) de chaque position a la partie de la trajectoire de reference proche, EN TEMPS, de l'instant courant
    (fenetre +/- fen s). Meme definition que analyse_retour.ecart_trace, mais sans sauter sur l'autre branche quand la
    trajectoire se croise elle-meme (centre du huit, ou le plus proche point de la courbe change de branche et fait
    chuter l'ecart a tort)."""
    A, B = R[:-1], R[1:]
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    n = len(P)
    w = max(3, int(round(fen / max(float(np.median(np.diff(t))), 1e-3))))
    out = np.empty(n)
    for i in range(n):
        lo, hi = max(0, i - w), min(n - 1, i + w)
        if hi <= lo:
            out[i] = math.hypot(*(P[i] - R[i]))
            continue
        a_, ab_, l2_ = A[lo:hi], AB[lo:hi], L2[lo:hi]
        u = np.clip(((P[i] - a_) * ab_).sum(1) / l2_, 0.0, 1.0)
        out[i] = np.sqrt(((P[i] - (a_ + u[:, None] * ab_)) ** 2).sum(1)).min()
    return 1000.0 * out


_CACHE = {}


def charger(path, cas):
    if path in _CACHE:
        return _CACHE[path]
    d = lire_depart(path)
    a = args_analyse(cas)
    r = analyser(d, a)
    r["d_tr"] = ecart_trace_local(np.column_stack((d["x"], d["y"])), np.column_stack((d["xr"], d["yr"])), d["t"])
    t = d["t"]
    t0, t1 = AC.CASES[cas][:2] if cas in AC.CASES else (2.0, None)
    m = (t >= t0) & ((t <= t1) if t1 is not None else True)
    bandes, genre = [], None
    if cas in SOFT:
        s0, per, on = SOFT[cas]
        k = 0
        while s0 + k * per < t[-1]:
            bandes.append((s0 + k * per, min(s0 + k * per + on, t[-1])))
            k += 1
        genre = "appl"
    elif cas in DETECT and r["ressenti"] is not None:
        debut = DETECT[cas][1]
        bandes = [(x, y) for x, y in r["ressenti"][0] if x >= debut]
        genre = "ress"
    out = dict(d=d, r=r, t=t, e=r["d_tr"], ept=r["e_pt"], t0=t0, moy=float(r["d_tr"][m].mean()), mx=float(r["d_tr"][m].max()),
               bandes=bandes, genre=genre, path=path, cas=cas)
    _CACHE[path] = out
    return out


def en_tete(fig, titre, sous):
    fig.text(0.012, 0.975, titre, ha="left", va="top", fontsize=15, fontweight="bold", color=INK)
    fig.text(0.012, 0.925, sous, ha="left", va="top", fontsize=10.5, color=INK2)


def pied(fig, texte):
    fig.text(0.012, 0.012, texte, ha="left", va="bottom", fontsize=8, color=INK2)


def poignee(ax, c, y=0.88, x0=0.012, x1=0.05):
    ax.plot([x0, x1], [y, y], transform=ax.transAxes, color=COUL[c], lw=3.2, solid_capstyle="round", clip_on=False)


# ------------------------------------------------------------------------------------------------- alignement des essais
def cap_ref(d, k=3):
    """Cap de la trajectoire de reference au depart (tangente sur les k premiers pas)."""
    return math.atan2(d["yr"][k] - d["yr"][0], d["xr"][k] - d["xr"][0])


def aligneur(d, ref):
    """Deplacement rigide qui amene la reference de l'essai d sur la reference de l'essai ref.
    Chaque essai a SA reference, ancree sur la pose du robot au lancement du noeud : si le robot n'est pas replace exactement au meme
    endroit, les references sont decalees. On les superpose pour que la vue de dessus montre les ecarts reels."""
    dphi = cap_ref(ref) - cap_ref(d)
    c, s = math.cos(dphi), math.sin(dphi)
    ox, oy = d["xr"][0], d["yr"][0]
    rx, ry = ref["xr"][0], ref["yr"][0]

    def f(X, Y):
        X = np.asarray(X, float) - ox
        Y = np.asarray(Y, float) - oy
        return rx + c * X - s * Y, ry + s * X + c * Y
    return f


def vers_robot(d):
    """Repere du robot a son depart (x vers l'avant, y vers la gauche), en cm."""
    c0, s0 = math.cos(d["phi"][0]), math.sin(d["phi"][0])
    ox, oy = d["x"][0], d["y"][0]
    return lambda X, Y: (100 * (c0 * (np.asarray(X) - ox) + s0 * (np.asarray(Y) - oy)),
                         100 * (-s0 * (np.asarray(X) - ox) + c0 * (np.asarray(Y) - oy)))


# ---------------------------------------------------------------------------------------------------------- figure : cas
ZOOM = ("loin10_pousse", "loin10_souffle", "loin10_chocs")       # cas ou le rattrapage du depart (100 a 150 mm) ecraserait l'effet des perturbations : echelle resserree


def legende_bas(fig, plt, cfgs, ref=True, bande=None, y=0.045):
    """Une seule legende pour toute la figure, en bas, hors des graphiques."""
    h, l = [], []
    if ref:
        h.append(plt.Line2D([], [], color=REF, lw=1.6, ls=(0, (5, 3))))
        l.append(T("ref"))
    for c in cfgs:
        h.append(plt.Line2D([], [], color=COUL[c], lw=2.6))
        l.append(lab_cfg(c))
    if bande:
        h.append(plt.Rectangle((0, 0), 1, 1, fc=BANDE, ec=AXE, lw=0.6))
        l.append(T(bande))
    fig.legend(h, l, frameon=False, fontsize=10, loc="lower center", ncol=len(h), bbox_to_anchor=(0.5, y), labelcolor=INK,
               handlelength=2.4, columnspacing=2.2)


def fig_cas(dossier, forme, cas, runs, plt, sortie):
    cfgs = [c for c in CFG if (cas, c) in runs]
    if not cfgs:
        return None
    S = {c: charger(un_essai(runs[(cas, c)]), cas) for c in cfgs}
    n = len(cfgs)
    fig = plt.figure(figsize=(13.0, 6.9), dpi=200)
    gs = fig.add_gridspec(n, 2, width_ratios=[1.0, 1.45], left=0.065, right=0.985, top=0.80, bottom=0.17, wspace=0.16, hspace=0.62)
    bx = fig.add_subplot(gs[:, 0])
    d0 = S[cfgs[0]]["d"]
    cx, cy = float(np.mean(d0["xr"])), float(np.mean(d0["yr"]))
    P = lambda X, Y: (100 * (np.asarray(X) - cx), 100 * (np.asarray(Y) - cy))
    rx, ry = P(d0["xr"], d0["yr"])
    bx.plot(rx, ry, color=REF, lw=1.2, ls=(0, (5, 3)), zorder=2)
    for c in cfgs:
        X, Y = P(*aligneur(S[c]["d"], d0)(S[c]["d"]["x"], S[c]["d"]["y"]))
        bx.plot(X, Y, color=COUL[c], lw=1.4, zorder=3, solid_capstyle="round")
    px, py = P(d0["x"][:1], d0["y"][:1])                # ou le robot est vraiment parti
    if math.hypot(px[0] - rx[0], py[0] - ry[0]) > 3.0:    # depart decale : deux reperes distincts
        bx.plot(px, py, "o", color=INK, ms=6, zorder=5)
        bx.annotate(T("dep_robot"), (px[0], py[0]), xytext=(-4, -14), textcoords="offset points", fontsize=8.5, color=INK, ha="left")
        bx.plot(rx[:1], ry[:1], "D", color=REF, ms=6, mec="white", mew=1.0, zorder=5)
        bx.annotate(T("dep_traj"), (rx[0], ry[0]), xytext=(7, 6), textcoords="offset points", fontsize=8.5, color=INK2)
    else:
        bx.plot(rx[:1], ry[:1], "o", color=INK, ms=5.5, zorder=5)
        nrm = math.hypot(rx[0], ry[0]) or 1.0
        ux, uy = rx[0] / nrm, ry[0] / nrm                    # vers l'exterieur de la figure, loin des traces
        bx.annotate(T("depart"), (rx[0], ry[0]), xytext=(15 * ux, 15 * uy), textcoords="offset points", fontsize=8.5, color=INK2,
                    ha="left" if ux > 0.3 else "right" if ux < -0.3 else "center", va="bottom" if uy > 0.3 else "top" if uy < -0.3 else "center")
    bx.margins(0.12)
    bx.set_aspect("equal", adjustable="datalim")
    bx.set_xlabel(T("x"), fontsize=9.5)
    bx.set_ylabel(T("y"), fontsize=9.5)
    bx.set_title(T("vue"), loc="left", fontsize=11, color=INK, fontweight="bold", pad=24)
    style(bx, "both")
    tmax = max(S[c]["t"][-1] for c in cfgs)
    zoom = cas in ZOOM
    if zoom:
        apres = [float(S[c]["e"][S[c]["t"] >= 4.0].max()) for c in cfgs]
        ymax = max(25.0, 1.4 * max(apres))
    else:
        ymax = max(float(S[c]["e"].max()) for c in cfgs) * 1.10
    axes = []
    for i, c in enumerate(cfgs):
        ax = fig.add_subplot(gs[i, 1], sharex=axes[0] if axes else None)
        axes.append(ax)
        s = S[c]
        for (a_, b_) in s["bandes"]:
            ax.axvspan(a_, b_, color=BANDE, lw=0, zorder=0)
        ax.plot(s["t"], s["e"], color=COUL[c], lw=1.5, zorder=3, solid_capstyle="round")
        ax.set_xlim(0, tmax)
        ax.set_ylim(0, ymax)
        style(ax, "y")
        # nom de la configuration (a gauche) et chiffres (a droite), AU-DESSUS du graphique : la courbe ne les recouvre jamais
        ax.plot([0.0, 0.035], [1.14, 1.14], transform=ax.transAxes, color=COUL[c], lw=3.2, solid_capstyle="round", clip_on=False)
        ax.text(0.045, 1.14, lab_cfg(c), transform=ax.transAxes, fontsize=10.5, color=INK, va="center", fontweight="bold")
        ax.text(1.0, 1.14, f"{T('moy')} {nb(s['moy'])} {T('mm')} · {T('max')} {nb(s['mx'])} {T('mm')} ({T('apres')} {nb(s['t0'], 0)} {T('s')})",
                transform=ax.transAxes, fontsize=9, color=INK2, va="center", ha="right")
        if zoom and i == 0:
            hors = float(s["e"].max())
            ax.text(3.0, 0.80 * ymax, "← " + T("hors_echelle").format(m=nb(hors, 0)), fontsize=8.8, color=INK2, va="center")
        if i < n - 1:
            ax.tick_params(labelbottom=False)
        if i == n // 2:
            ax.set_ylabel(T("ecart"), fontsize=9.5)
    axes[0].set_title(T("ecart_t"), loc="left", fontsize=11, color=INK, fontweight="bold", pad=24)
    axes[-1].set_xlabel(T("t"), fontsize=9.5)
    genre = next((S[c]["genre"] for c in cfgs if S[c]["bandes"]), None)
    legende_bas(fig, plt, cfgs, bande=genre)
    en_tete(fig, f"{T(forme)} · {lab_cas(cas)}", T("src"))
    pied(fig, os.path.join(dossier, f"{cas}__*__*.csv"))
    fig.savefig(sortie)
    plt.close(fig)
    return sortie


# ----------------------------------------------------------------------------------------------- figure : observateur
def fig_observateur(dossier, forme, cas, runs, plt, sortie):
    """Perturbation APPLIQUEE (chocs logiciels : commande envoyee - commande calculee, apres limite des roues) et perturbation ESTIMEE par
    l'observateur, sur le meme graphique et dans la meme unite (rad/s sur la vitesse angulaire demandee), puis l'ecart qui en resulte.
    L'estimation est tracee deux fois : celle que la commande utilise (bornee a +/-0,30 rad/s) et celle d'avant le plafond, recalculee depuis le log
    avec le meme modele (obs_hl.py), pour voir si l'observateur retrouve la perturbation quand on le laisse faire. Poussees et souffleur : la
    perturbation appliquee n'est pas mesuree, on ne trace que l'estimation et la fenetre."""
    if (cas, "fntsm_dob") not in runs or cas in ("nominal", "loin10"):
        return None
    path = un_essai(runs[(cas, "fntsm_dob")])
    s = charger(path, cas)
    d = s["d"]
    if d.get("dh") is not None:
        dh = d["dh"][1]
    elif d.get("dh_hl") is not None:
        dh = d["dh_hl"][1]
    else:
        return None
    t = s["t"]
    appl, dem = None, AMPL.get(cas)
    if s["genre"] == "appl" and d.get("w_env") is not None:
        a_ = np.asarray(d["w_env"], float) - np.asarray(d["w"], float)           # perturbation reellement appliquee (apres limite des roues et quantification)
        appl = np.convolve(np.pad(a_, (1, 1), mode="edge"), np.ones(3) / 3.0, mode="valid")
    brut = None
    try:
        import obs_hl
        t_, _vc, wc, _vm, wm, _emb = obs_hl.lire_log(path)
        if len(t_) == len(t):
            P_ = obs_hl.PARAM["w"]
            brut = obs_hl.estimer_axe(wc, wm, P_["K"], P_["td"], P_["tau"], float(np.median(np.diff(t_))), 0.3, dmax=None)
    except (Exception, SystemExit):
        brut = None
    series = [np.asarray(dh, float)] + [x for x in (appl, brut) if x is not None]
    hi = max([0.30] + [float(np.max(x)) for x in series] + ([dem] if appl is not None and dem else []))
    lo = min([-0.06] + [float(np.min(x)) for x in series])
    fig = plt.figure(figsize=(13.0, 6.9), dpi=200)
    gs = fig.add_gridspec(2, 1, left=0.07, right=0.985, top=0.79, bottom=0.25, hspace=0.50, height_ratios=[1.15, 1])
    a1 = fig.add_subplot(gs[0])
    a2 = fig.add_subplot(gs[1], sharex=a1)
    for ax in (a1, a2):
        for (x0, x1) in s["bandes"]:
            ax.axvspan(x0, x1, color=BANDE, lw=0, zorder=0)
        style(ax, "y")
    a1.set_ylim(lo * 1.15 if lo < 0 else lo, hi + 0.10 * (hi - lo))
    a1.axhline(0.0, color=AXE, lw=0.8, zorder=1)
    a1.axhline(0.30, color=REF, lw=1.0, ls=(0, (4, 3)), zorder=1)
    a1.text(t[0] + 0.15, 0.30 + 0.012 * (hi - lo) / 0.4, T("plafond") + (" +0,30 rad/s" if LANG == "fr" else " +0.30 rad/s"), ha="left", va="bottom", fontsize=8.8, color=INK2)
    if lo < -0.2:
        a1.axhline(-0.30, color=REF, lw=1.0, ls=(0, (4, 3)), zorder=1)
    if appl is not None and dem:
        for (x0, x1) in s["bandes"]:
            a1.hlines(dem, x0, x1, colors=INK2, linestyles=(0, (3, 2)), lw=1.1, zorder=2)
    if appl is not None:
        a1.plot(t, appl, color=INK, lw=1.3, zorder=4)
    if brut is not None:
        a1.plot(t, brut, color=COUL["fntsm_dob"], lw=1.1, ls=(0, (4, 2)), zorder=3)
    a1.plot(t, dh, color=COUL["fntsm_dob"], lw=1.6, zorder=5)
    a1.set_ylabel(T("d_pert"), fontsize=9.5)
    a1.tick_params(labelbottom=False)
    titre1 = {"fr": "Perturbation appliquée et perturbation estimée", "en": "Applied and estimated disturbance"}[LANG] if appl is not None \
        else T("d_est").split(" (")[0].capitalize()
    a1.set_title(titre1, loc="left", fontsize=11, color=INK, fontweight="bold", pad=10)
    a2.plot(t, s["e"], color=COUL["fntsm_dob"], lw=1.5, zorder=3)
    a2.set_ylabel(T("ecart"), fontsize=9.5)
    a2.set_xlabel(T("t"), fontsize=9.5)
    a2.set_ylim(bottom=0)
    a2.set_title(T("ecart_t"), loc="left", fontsize=11, color=INK, fontweight="bold", pad=10)
    a2.set_xlim(0, t[-1])
    # legende unique, sous les graphiques
    h, l = [], []
    if appl is not None:
        h.append(plt.Line2D([], [], color=INK, lw=1.6)); l.append(T("l_appl"))
        if dem:
            h.append(plt.Line2D([], [], color=INK2, lw=1.3, ls=(0, (3, 2)))); l.append(T("l_dem").format(a=nb(dem, 1)))
    h.append(plt.Line2D([], [], color=COUL["fntsm_dob"], lw=2.0)); l.append(T("l_est") if appl is not None else T("l_est_seule"))
    if brut is not None:
        h.append(plt.Line2D([], [], color=COUL["fntsm_dob"], lw=1.3, ls=(0, (4, 2)))); l.append(T("l_brut"))
    if s["bandes"]:
        h.append(plt.Rectangle((0, 0), 1, 1, fc=BANDE, ec=AXE, lw=0.6)); l.append(T(s["genre"]))
    fig.legend(h, l, frameon=False, fontsize=9.8, loc="lower center", ncol=2, bbox_to_anchor=(0.5, 0.045), labelcolor=INK,
               handlelength=2.6, columnspacing=2.4)
    en_tete(fig, f"{T(forme)} · {lab_cas(cas)} · {lab_cfg('fntsm_dob')}", T("obs_t2") if appl is not None else T("obs_t"))
    if appl is not None and brut is not None and s["bandes"]:
        m = np.zeros(len(t), bool)
        for (x0, x1) in s["bandes"]:
            m |= (t >= x0) & (t < x1)
        if m.any():
            fig.text(0.012, 0.885, T("moy_chocs").format(a=nb(float(appl[m].mean()), 2), e=nb(float(np.asarray(dh)[m].mean()), 2),
                                                         r=nb(float(brut[m].mean()), 2)), ha="left", va="top", fontsize=9.8, color=INK)
    fig.text(0.012, 0.034, T("note_obs"), ha="left", va="bottom", fontsize=8, color=INK2)
    pied(fig, path)
    fig.savefig(sortie)
    plt.close(fig)
    return sortie


# ------------------------------------------------------------------------------------------------------ figure : synthese
def fig_synthese(dossier, forme, runs, plt, sortie, lignes_csv):
    cas_l = [c for c in CAS_TXT if any((c, k) in runs for k in CFG)]
    cfgs = [c for c in CFG if any((cc, c) in runs for cc in cas_l)]
    if len(cas_l) < 1 or not cfgs:
        return None
    M = {}
    for cas in cas_l:
        for c in cfgs:
            if (cas, c) in runs:
                v = [charger(p, cas) for p in runs[(cas, c)]]
                M[(cas, c)] = ([x["moy"] for x in v], [x["mx"] for x in v])
                for p, x in zip(runs[(cas, c)], v):
                    lignes_csv.append(dict(dossier=os.path.basename(dossier.rstrip("/")), cas=cas, config=c, fichier=os.path.basename(p),
                                           ecart_moyen_mm=round(x["moy"], 2), ecart_max_mm=round(x["mx"], 2), fenetre_depuis_s=x["t0"]))
    fig = plt.figure(figsize=(13.0, 5.6), dpi=200)
    gs = fig.add_gridspec(1, 2, left=0.055, right=0.99, top=0.80, bottom=0.30, wspace=0.12)
    nc, nk = len(cas_l), len(cfgs)
    larg = 0.8 / nk
    for j, (nom, idx) in enumerate(((T("moy_t"), 0), (T("max_t"), 1))):
        ax = fig.add_subplot(gs[j])
        top = 0
        for i, cas in enumerate(cas_l):
            for k, c in enumerate(cfgs):
                if (cas, c) not in M:
                    continue
                vals = M[(cas, c)][idx]
                m = float(np.mean(vals))
                x = i + (k - (nk - 1) / 2) * larg
                ax.bar(x, m, width=larg * 0.9, color=COUL[c], lw=0, zorder=3)
                if len(vals) > 1:
                    ax.plot([x] * len(vals), vals, "o", color=INK, ms=2.6, zorder=4)
                ax.text(x, max(vals + [m]) + 0.012 * 100, nb(m), ha="center", va="bottom", fontsize=7.6, color=INK, zorder=5)
                top = max(top, max(vals + [m]))
        ax.set_ylim(0, top * 1.16)
        ax.set_xticks(range(nc))
        ax.set_xticklabels(["\n".join(textwrap.wrap(lab_cas(c), 17)) for c in cas_l], fontsize=8)
        ax.set_title(nom, loc="left", fontsize=11, color=INK, fontweight="bold")
        style(ax, "y")
    handles = [plt.Rectangle((0, 0), 1, 1, color=COUL[c]) for c in cfgs]
    fig.legend(handles, [lab_cfg(c) for c in cfgs], frameon=False, fontsize=10, loc="lower center", ncol=nk, bbox_to_anchor=(0.5, 0.0), labelcolor=INK)
    en_tete(fig, f"{T(forme)} · {T('synthese')}", T("src"))
    fig.savefig(sortie)
    plt.close(fig)
    return sortie


# ------------------------------------------------------------------------------------------------------- figure : depart
def fig_depart(dossier, forme, runs, plt, sortie):
    cas = "loin10"
    cfgs = [c for c in CFG if (cas, c) in runs]
    if not cfgs:
        return None
    S = {c: charger(un_essai(runs[(cas, c)]), cas) for c in cfgs}
    fig = plt.figure(figsize=(13.0, 5.8), dpi=200)
    gs = fig.add_gridspec(1, 2, width_ratios=[1.35, 1.0], left=0.065, right=0.985, top=0.80, bottom=0.17, wspace=0.17)
    ax, bx = fig.add_subplot(gs[0]), fig.add_subplot(gs[1])
    tmax = 12.0
    ax.axhline(10.0, color=REF, lw=1.0, ls=(0, (4, 3)), zorder=1)
    ax.text(tmax, 10.0, T("seuil") + " ", ha="right", va="bottom", fontsize=8.5, color=INK2)
    for c in cfgs:
        s = S[c]
        m = s["t"] <= tmax
        tc = s["r"]["tc"]
        etiq = lab_cfg(c) + (f" : {nb(tc)} {T('s')}" if tc is not None else "")
        ax.plot(s["t"][m], s["ept"][m], color=COUL[c], lw=1.9, label=etiq, zorder=3, solid_capstyle="round")
        if tc is not None:
            j = int(np.searchsorted(s["t"], tc))
            ax.plot([tc], [s["ept"][j]], MARQ[c], ms=7, color=COUL[c], mec="white", mew=1.4, zorder=4)
    ax.set_xlim(0, tmax)
    ax.set_ylim(bottom=0)
    ax.set_xlabel(T("t") + "   |   " + {"fr": "marqueur = début de la tenue sous 10 mm", "en": "marker = start of staying under 10 mm"}[LANG], fontsize=9.5)
    ax.set_ylabel(T("dist_pt"), fontsize=9.5)
    ax.set_title(T("rejoindre"), loc="left", fontsize=11, color=INK, fontweight="bold")
    style(ax, "y")
    ax.legend(frameon=False, fontsize=9.5, loc="upper right", labelcolor=INK, title=T("t_dix"), title_fontsize=9)
    d0 = S[cfgs[0]]["d"]
    tr = vers_robot(d0)
    m0 = d0["t"] <= 10.0
    rx, ry = tr(d0["xr"][m0], d0["yr"][m0])
    bx.plot(rx, ry, color=REF, lw=1.5, ls=(0, (5, 3)), label=T("ref"), zorder=2)
    xs, ys = [rx], [ry]
    for c in cfgs:
        dd = S[c]["d"]
        m = dd["t"] <= 6.0
        X, Y = vers_robot(dd)(dd["x"][m], dd["y"][m])          # repere du robot a SON depart : les essais ne sont pas replaces au millimetre
        bx.plot(X, Y, color=COUL[c], lw=1.9, zorder=3, solid_capstyle="round")
        xs.append(X)
        ys.append(Y)
    bx.plot([0], [0], "o", color=INK, ms=6.5, zorder=5)
    bx.annotate(T("dep_robot"), (0, 0), xytext=(0, -17), textcoords="offset points", fontsize=8.8, color=INK, ha="center")
    px, py = tr(d0["xr"][:1], d0["yr"][:1])
    bx.plot(px, py, "D", color=REF, ms=6.5, mec="white", mew=1.2, zorder=5)
    bx.annotate(T("dep_traj"), (px[0], py[0]), xytext=(7, 6), textcoords="offset points", fontsize=8.8, color=INK2)
    bx.set_aspect("equal", adjustable="box")
    X_, Y_ = np.concatenate(xs), np.concatenate(ys)
    bx.set_xlim(X_.min() - 3, X_.max() + 3)
    bx.set_ylim(Y_.min() - 3, Y_.max() + 3)
    bx.set_xlabel(T("dev"), fontsize=9.5)
    bx.set_ylabel(T("gau"), fontsize=9.5)
    bx.set_title(T("zoom"), loc="left", fontsize=11, color=INK, fontweight="bold")
    style(bx, "both")
    en_tete(fig, f"{T(forme)} · {lab_cas(cas)}", T("src"))
    pied(fig, os.path.join(dossier, f"{cas}__*__*.csv"))
    fig.savefig(sortie)
    plt.close(fig)
    return sortie


# -------------------------------------------------------------------------------------------------------- figure : serie
def fig_serie(dossier, plt, sortie, csv_out):
    a = SimpleNamespace(dossier=dossier, seuil=10.0, tenue=1.0, fenetre=10.0, base=[9.0, 12.0], seuil_w=0.15, seuil_v=0.03,
                        hors_ligne=True, debut_pert=6.0, fenetre_pert=[12.0, 28.0])
    L = calculer_serie(a)
    if not L:
        return None
    cfgs = [c for c in CFG if any(l["cfg"] == c for l in L)]
    rows = []
    for l in L:
        rows.append(dict(cas=l["cas"], config=l["cfg"], bloc=l["rep"], convergence_s=None if l["tc"] is None else round(l["tc"], 2),
                         fenetre_moy_mm=None if l["fen"][0] is None else round(l["fen"][0], 2), fenetre_max_mm=None if l["fen"][1] is None else round(l["fen"][1], 2),
                         poussees_detectees=l["nev"], dose_rad=None if l["dose"] is None else round(l["dose"], 3), poussees_comptees=l["npous"],
                         pic_moyen_par_poussee_mm=None if l["pic_ev"] is None else round(l["pic_ev"], 2)))
    with open(csv_out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    fig = plt.figure(figsize=(13.0, 6.0), dpi=200)
    gs = fig.add_gridspec(1, 2, left=0.06, right=0.95, top=0.80, bottom=0.19, wspace=0.14, width_ratios=[1.15, 1.0])
    ax, bx = fig.add_subplot(gs[0]), fig.add_subplot(gs[1])
    rng = np.random.default_rng(3)
    top = 0
    for i, c in enumerate(cfgs):
        for off, cas, plein in ((-0.2, "loin10", False), (0.2, "loin10_pousse", True)):
            v = [l["fen"][0] for l in L if l["cfg"] == c and l["cas"] == cas and l["fen"][0] is not None]
            if not v:
                continue
            x = i + off
            xs = x + rng.uniform(-0.06, 0.06, len(v))
            ax.plot(xs, v, MARQ[c], ms=7.5, mfc=COUL[c] if plein else "white", mec=COUL[c], mew=1.6, zorder=4, ls="none")
            m = float(np.mean(v))
            ax.plot([x - 0.14, x + 0.14], [m, m], color=INK, lw=2.4, zorder=5, solid_capstyle="butt")
            ax.text(x, max(v) + 0.28, nb(m), ha="center", va="bottom", fontsize=9, color=INK, zorder=6)
            top = max(top, max(v))
    ax.set_xticks(range(len(cfgs)))
    ax.set_xticklabels([lab_cfg(c) for c in cfgs], fontsize=9.5)
    ax.set_ylim(0, top * 1.2)
    ax.set_ylabel(T("ecart"), fontsize=9.5)
    ax.set_title(T("fen_moy"), loc="left", fontsize=11, color=INK, fontweight="bold")
    style(ax, "y")
    h = [plt.Line2D([], [], marker="o", mfc="white", mec=INK2, mew=1.5, ls="none", ms=8, label=T("sans_p")),
         plt.Line2D([], [], marker="o", mfc=INK2, mec=INK2, ls="none", ms=8, label=T("avec_p")),
         plt.Line2D([], [], color=INK, lw=2.4, label=T("moyenne"))]
    ax.legend(handles=h, frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, labelcolor=INK)
    top = 0
    for i, c in enumerate(cfgs):
        pics = [p for l in L if l["cfg"] == c and l["cas"] == "loin10_pousse" for p in l["pics"]]
        if not pics:
            continue
        xs = i + rng.uniform(-0.22, 0.22, len(pics))
        bx.plot(xs, pics, MARQ[c], ms=5.5, mfc=COUL[c], mec="white", mew=0.7, alpha=0.9, ls="none", zorder=4)
        m = float(np.mean(pics))
        bx.plot([i - 0.3, i + 0.3], [m, m], color=INK, lw=2.4, zorder=5, solid_capstyle="butt")
        bx.text(i + 0.33, m, nb(m), ha="left", va="center", fontsize=9, color=INK)
        rv = [l["rev"] for l in L if l["cfg"] == c and l["cas"] == "loin10_pousse" and l["rev"]]
        nr, nt = sum(x[0] for x in rv), sum(x[1] for x in rv)
        bx.text(i, -0.10, f"{nr}/{nt}\n{T('revenues')}", transform=bx.get_xaxis_transform(), ha="center", va="top", fontsize=8.8, color=INK2, linespacing=1.3)
        top = max(top, max(pics))
    bx.axhline(10.0, color=REF, lw=1.0, ls=(0, (4, 3)), zorder=1)
    bx.text(1.01, 10.0, T("seuil_2l"), transform=bx.get_yaxis_transform(), ha="left", va="center", fontsize=8.5, color=INK2, clip_on=False)
    bx.set_xlim(-0.6, len(cfgs) - 0.3)
    bx.set_xticks(range(len(cfgs)))
    bx.set_xticklabels([lab_cfg(c) for c in cfgs], fontsize=9.5)
    bx.tick_params(axis="x", pad=2)
    bx.set_ylim(0, max(top * 1.12, 11))
    bx.set_ylabel(T("pic_y"), fontsize=9.5)
    bx.set_title(T("pic_p"), loc="left", fontsize=11, color=INK, fontweight="bold")
    style(bx, "y")
    nbl = len({l["rep"] for l in L})
    en_tete(fig, T("serie_t"), f"{nbl} {T('n_blocs')} · {T('un_bloc')} ({T('gauche')}) · {T('un_pt')} ({T('droite')}) · " + T("src").split(";")[0])
    pied(fig, dossier)
    fig.savefig(sortie)
    plt.close(fig)
    return sortie


# ------------------------------------------------------------------------------------------------------------------ main
def main():
    global LANG, SOURCE, BLOC
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dossier", nargs="*", default=[], help="dossiers d'essais <cas>__<config>__<bloc>.csv (un par forme : demo_cercle demo_huit)")
    ap.add_argument("--serie", help="dossier de la serie loin10 / loin10_pousse (campagne_loin)")
    ap.add_argument("--langues", nargs="+", default=["fr", "en"], choices=["fr", "en"])
    ap.add_argument("--bloc", type=int, help="bloc a montrer sur les figures d'un essai (ex. --bloc 2 : l'essai filme) ; la synthese garde tous les blocs")
    ap.add_argument("--source", choices=["reel", "sim"], default="reel", help="reel (defaut) ou sim : change la mention de source sur les figures")
    ap.add_argument("--sortie", default="figures_presentation", help="dossier de sortie (defaut figures_presentation)")
    a = ap.parse_args()
    if not a.dossier and not a.serie:
        ap.error("donner --dossier et/ou --serie")
    SOURCE = a.source
    BLOC = a.bloc
    os.makedirs(a.sortie, exist_ok=True)
    plt = plt_setup()
    faits = []
    for dos in a.dossier:
        runs, forme = decouvrir(dos)
        if not runs:
            print(f"!! {dos} : aucun fichier <cas>__<config>__<bloc>.csv")
            continue
        nom = os.path.basename(dos.rstrip("/"))
        lignes = []
        for lang in a.langues:
            LANG = lang
            cas_l = [c for c in CAS_TXT if any((c, k) in runs for k in CFG)]
            for cas in cas_l:
                for fonc, suf in ((fig_cas, ""), (fig_observateur, "_observateur")):
                    try:
                        r = fonc(dos, forme, cas, runs, plt, os.path.join(a.sortie, f"fig_{nom}_{cas}{suf}_{lang}.png"))
                        if r:
                            faits.append(r)
                    except Exception as e:       # une figure qui echoue ne doit pas arreter les autres
                        print(f"!! figure {cas}{suf} ({lang}) ignoree : {type(e).__name__}: {e}")
            for fonc, suf in ((fig_depart, "depart"),):
                try:
                    r = fonc(dos, forme, runs, plt, os.path.join(a.sortie, f"fig_{nom}_{suf}_{lang}.png"))
                    if r:
                        faits.append(r)
                except Exception as e:
                    print(f"!! figure {suf} ({lang}) ignoree : {type(e).__name__}: {e}")
            try:
                tmp = [] if lang != a.langues[0] else lignes
                r = fig_synthese(dos, forme, runs, plt, os.path.join(a.sortie, f"fig_{nom}_synthese_{lang}.png"), tmp)
                if r:
                    faits.append(r)
            except Exception as e:
                print(f"!! figure synthese ({lang}) ignoree : {type(e).__name__}: {e}")
        if lignes:
            with open(os.path.join(a.sortie, f"donnees_{nom}.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(lignes[0].keys()))
                w.writeheader()
                w.writerows(lignes)
            faits.append(os.path.join(a.sortie, f"donnees_{nom}.csv"))
    if a.serie:
        for lang in a.langues:
            LANG = lang
            try:
                r = fig_serie(a.serie, plt, os.path.join(a.sortie, f"fig_serie_{lang}.png"), os.path.join(a.sortie, "donnees_serie.csv"))
                if r:
                    faits.append(r)
            except Exception as e:
                print(f"!! figure serie ({lang}) ignoree : {type(e).__name__}: {e}")
        faits.append(os.path.join(a.sortie, "donnees_serie.csv"))
    print(f"\n{len(faits)} fichiers dans {a.sortie}/ :")
    for f in faits:
        print("  ", os.path.basename(f))


if __name__ == "__main__":
    main()
