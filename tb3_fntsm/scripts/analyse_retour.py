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
Perturbation PHYSIQUE (souffleur tenu a la main) : les instants ne suivent PAS l'horaire du signal. Avec --ressenti, les evenements ne
viennent plus de l'horaire mais de ce que le robot a RESSENTI : estimation de perturbation de l'observateur (colonnes dh_v, dh_w du log,
boucle interne `dob` ou `fntsm_dob`, log_extra:=true). Un evenement = |dh_w| > 0,15 rad/s ou |dh_v| > 0,03 m/s (2 pas de suite ; fin apres 3 pas
sous la moitie du seuil ; seuils releves si le bruit de 1 a 4 s de suivi est plus fort), les evenements separes de moins de --fusion s
(defaut 0,5) sont fusionnes. Pic, ecart avant l'evenement suivant et temps de retour sont calcules pour chacun.
  python3 analyse_retour.py souffle_pilote.csv --ressenti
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
    W = np.array([float(r["w_cmd"]) for r in rows])
    return t, P, R, W


def lire_dh(path, hors_ligne=False):
    """Estimation de perturbation (dh_v en m/s, dh_w en rad/s), memes lignes que lire(). Celle de l'observateur embarque si le log l'a ;
    avec hors_ligne=True, ou pour un essai sans observateur, celle de obs_hl.py recalculee depuis v_cmd, w_cmd, v_meas, w_meas (log_extra:=true)."""
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "TRACK"]
    emb = bool(rows) and "dh_w" in rows[0] and "dh_v" in rows[0]
    if not hors_ligne and not emb:
        raise SystemExit(f"{path} : pas de colonnes dh_v / dh_w. --ressenti demande une boucle interne avec observateur "
                         "(dob ou fntsm_dob) : sans observateur, le robot ne peut rien ressentir ; utiliser --hors-ligne (estimateur recalcule depuis le log), "
                         "l'horaire, ou la video.")
    t = np.array([float(r["t"]) for r in rows])
    t = t - t[0]
    if hors_ligne:
        import obs_hl
        _, vc, wc, vm, wm, _ = obs_hl.lire_log(path)
        hv, hw = obs_hl.estimer_log(t, vc, wc, vm, wm)
        return t, hv, hw
    return t, np.array([float(r["dh_v"]) for r in rows]), np.array([float(r["dh_w"]) for r in rows])


def evenements_ressentis(t, dhv, dhw, seuil_v=0.03, seuil_w=0.15, fusion=0.5, grace=1.0, fin_base=4.0, debut_base=None):
    """Intervalles (debut, fin) ou le robot RESSENT une perturbation (meme detecteur que rviz_suivi.py). -> (liste, seuil_v, seuil_w, bruit)
    bruit = (mediane, max) de |dh_w| entre debut_base (defaut : grace) et fin_base s de suivi (1 et 4 s par defaut ; --base pour un essai
    a depart decale, ou la convergence perturbe l'estimation pendant les premieres secondes). Les evenements sont comptes des grace s."""
    av, aw = np.abs(dhv), np.abs(dhw)
    cal = (t >= (grace if debut_base is None else debut_base)) & (t < fin_base)
    bruit = (float(np.median(aw[cal])), float(aw[cal].max())) if cal.sum() >= 20 else (float("nan"), float("nan"))
    if cal.sum() >= 20:
        for j, (a_, plancher, plafond) in enumerate(((av, seuil_v, 0.08), (aw, seuil_w, 0.5))):
            med = float(np.median(a_[cal]))
            mad = 1.4826 * float(np.median(np.abs(a_[cal] - med)))
            nouveau = min(max(plancher, med + 6.0 * mad), plafond)
            if j == 0:
                seuil_v = nouveau
            else:
                seuil_w = nouveau
    haut = (av > seuil_v) | (aw > seuil_w)
    bas = (av < 0.5 * seuil_v) & (aw < 0.5 * seuil_w)
    evs, on, n_h, n_b, deb = [], False, 0, 0, None
    for i in range(len(t)):
        if t[i] < grace:
            continue
        if not on:
            n_h = n_h + 1 if haut[i] else 0
            if n_h >= 2:
                on, n_b, deb = True, 0, float(t[i - 1])         # debut = 1er des 2 pas au-dessus du seuil
        else:
            n_b = n_b + 1 if bas[i] else 0
            if n_b >= 3:
                evs.append((deb, float(t[i - 2])))              # fin = 1er des 3 pas sous la moitie du seuil
                on, n_h = False, 0
    if on:
        evs.append((deb, float(t[-1])))
    fus = []
    for e in evs:                                               # un meme souffle coupe un instant n'est qu'un evenement
        if fus and e[0] - fus[-1][1] < fusion:
            fus[-1] = (fus[-1][0], e[1])
        else:
            fus.append(e)
    return fus, seuil_v, seuil_w, bruit


def par_evenement(t, d, evs, seuil, horizon=2.0):
    """Une ligne par evenement : (numero, debut, pic, ecart avant le suivant, temps de retour ou None, complet, fin).
    Pic = maximum de l'ecart entre le debut de l'evenement et le suivant (ou la fin de l'essai) ; retour = comme chocs() : duree entre la fin de
    l'evenement et l'instant a partir duquel l'ecart RESTE sous le seuil jusqu'au suivant ; complet = au moins `horizon` s de mesure apres la fin."""
    fin_essai = t[-1]
    out = []
    for k, (deb, fin) in enumerate(evs):
        suivant = evs[k + 1][0] if k + 1 < len(evs) else fin_essai
        m = (t >= deb) & (t < suivant)
        if not m.any():
            continue
        pic = float(d[m].max())
        pre = (t >= suivant - 0.5) & (t <= suivant)
        avant = float(d[pre].mean()) if k + 1 < len(evs) else float("nan")
        w = np.where((t >= fin) & (t < suivant))[0]
        if len(w) == 0:
            retour = None
        else:
            haut = w[d[w] >= seuil]
            if len(haut) == 0:
                retour = 0.0
            elif haut[-1] == w[-1]:
                retour = None
            else:
                retour = float(t[haut[-1] + 1] - fin)
        complet = (k + 1 < len(evs)) or (fin_essai - fin >= horizon)
        out.append((k + 1, deb, pic, avant, retour, complet, fin))
    return out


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
    if not lignes:
        return dict(n=0, pic=float("nan"), avant=float("nan"), revenus=0, retour=None)
    pics = [l[2] for l in lignes]
    avant = [l[3] for l in lignes if not math.isnan(l[3])]
    ret = [l[4] for l in lignes if l[4] is not None]
    return dict(n=len(lignes), pic=float(np.mean(pics)), avant=float(np.mean(avant)) if avant else float("nan"), revenus=len(ret),
                retour=float(np.mean(ret)) if ret else None)


def figure(series, t0, periode, duree, seuil, chemin, bandes=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ENC, ENC2, GRILLE, BANDE = "#0b0b0b", "#52514e", "#e3e2dd", "#eceae6"
    COUL = ["#2a78d6", "#eb6834", "#1baf7a"]                      # bleu, orange, aqua (palette validee, ordre fixe)
    fig, ax = plt.subplots(figsize=(10, 4.2), dpi=160)
    fig.patch.set_facecolor("#fcfcfb"); ax.set_facecolor("#fcfcfb")
    tmax = max(s[1][-1] for s in series)
    if bandes is None:
        k = 0
        while t0 + k * periode < tmax:
            ax.axvspan(t0 + k * periode, min(t0 + k * periode + duree, tmax), color=BANDE, lw=0, zorder=0)
            k += 1
    else:
        for (b0, b1) in bandes:
            ax.axvspan(b0, min(b1, tmax), color=BANDE, lw=0, zorder=0)
    ax.axhline(seuil, color=ENC2, lw=0.8, ls=(0, (4, 3)), zorder=1)
    ax.text(0.2, seuil, f"seuil {vir(seuil, 0)} mm", va="bottom", ha="left", fontsize=8, color=ENC2)     # a gauche : avant le 1er choc, rien d'autre ici
    for i, (nom, t, d) in enumerate(series[:3]):
        ax.plot(t, d, color=COUL[i], lw=1.6, label=nom, zorder=3, solid_capstyle="round")
    ax.set_xlim(0, tmax); ax.set_ylim(bottom=0)
    ax.set_xlabel("temps de suivi (s) ; bandes grises : " + ("perturbation ressentie par le robot" if bandes is not None else "chocs"), color=ENC2, fontsize=9)
    ax.set_ylabel("écart de la trace à la trajectoire (mm)", color=ENC2, fontsize=9)
    ax.set_title("Retour sur la trajectoire " + ("après chaque perturbation ressentie" if bandes is not None else "entre les chocs"), loc="left", fontsize=11, color=ENC, fontweight="bold")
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
    ap.add_argument("--ressenti", action="store_true",
                    help="evenements = ce que le robot a RESSENTI (observateur dh_v, dh_w du log), pas l'horaire : pour le souffleur tenu a la main")
    ap.add_argument("--base", type=float, nargs=2, default=[1.0, 4.0], metavar=("T0", "T1"),
                    help="avec --ressenti : fenetre (s de suivi) ou le bruit de l'estimation est mesure, sans souffle ; defaut 1 4. "
                         "Essai a depart decale : prendre une fenetre APRES la convergence (ex. --base 9 12), et ne pas souffler dedans")
    ap.add_argument("--hors-ligne", action="store_true",
                    help="avec --ressenti : estimation recalculee depuis le log (obs_hl.py), pour un essai SANS observateur (sans, fntsm) ou pour comparer les "
                         "configurations avec la meme definition ; a valider d'abord avec  python3 obs_hl.py --valider <log fntsm_dob>")
    ap.add_argument("--fusion", type=float, default=0.5, help="avec --ressenti : evenements separes de moins de ... s fusionnes (defaut 0,5)")
    ap.add_argument("--seuil-w", type=float, default=0.15, help="avec --ressenti : seuil de |dh_w| en rad/s (defaut 0,15)")
    ap.add_argument("--seuil-v", type=float, default=0.03, help="avec --ressenti : seuil de |dh_v| en m/s (defaut 0,03)")
    ap.add_argument("--fig", help="ecrit une figure PNG (3 essais au plus)")
    ap.add_argument("--sans-tableau", action="store_true", help="resume seulement")
    a = ap.parse_args()
    noms = a.etiquettes if a.etiquettes else [os.path.basename(p) for p in a.logs]
    if len(noms) != len(a.logs):
        raise SystemExit("--etiquettes : autant de noms que de logs")
    series, res = [], []
    for path, nom in zip(a.logs, noms):
        t, P, R, W = lire(path)
        d = ecart_trace(P, R)
        m = t >= a.t0
        evs = None
        if a.ressenti:
            th, dhv, dhw = lire_dh(path, a.hors_ligne)
            evs, sv, sw, bruit = evenements_ressentis(th, dhv, dhw, a.seuil_v, a.seuil_w, a.fusion, 1.0, a.base[1], a.base[0])
            L = par_evenement(t, d, evs, a.seuil)
            print(f"\n{nom} : seuils de perturbation ressentie |dh_w| > {vir(sw, 2)} rad/s, |dh_v| > {vir(sv, 3)} m/s "
                  f"(bruit de {vir(a.base[0], 0)} a {vir(a.base[1], 0)} s : mediane {vir(bruit[0], 3)}, max {vir(bruit[1], 3)} rad/s)")
            if not L:
                print("  AUCUNE perturbation ressentie : l'observateur n'a rien senti (force trop faible, ou retenue par les roues). "
                      "Sans evenement il n'y a ni pic ni retour a calculer ; voir la video pour le deplacement reel.")
                L = [(0, 0.0, 0.0, 0.0, None, False, 0.0)]
        else:
            L = chocs(t, d, a.t0, a.periode, a.duree_choc, a.seuil)
        if not L:
            raise SystemExit(f"{path} : aucun choc complet apres {a.t0} s (essai trop court ou mauvais horaire ?)")
        series.append((nom, t, d, evs))
        agit = float(np.abs(np.diff(W)).mean())                 # agitation de w : variation moyenne par pas (comme rug_w de analyse_campagne.py)
        res.append((nom, float(d[m].mean()), float(d[m].max()), resume(L), L, agit))
        if not a.sans_tableau and a.ressenti and evs:
            tot = sum(e[1] - e[0] for e in evs)
            print(f"  {len(evs)} perturbation(s) ressentie(s), {vir(tot)} s au total sur {vir(t[-1])} s de suivi")
            print(f"  evt  debut(s)  fin(s)  duree(s)  pic(mm)  avant_le_suivant(mm)  reste<{vir(a.seuil, 0)}mm_apres(s)")
            for (n, deb, pic, avant, ret, ok, fin) in L:
                print(f"  {n:3d}  {vir(deb):>7}  {vir(fin):>6}  {vir(fin - deb):>8}  {vir(pic):>7}  {vir(avant):>20}  {vir(ret) if ret is not None else 'non':>15}"
                      + ("" if ok else "   (fin d'essai : pas assez de recul, non compte)"))
        elif not a.sans_tableau and not a.ressenti:
            print(f"\n{nom}  ({os.path.basename(path)}) : {len(L)} chocs de {vir(a.duree_choc)} s toutes les {vir(a.periode)} s")
            print(f"  choc  debut(s)  pic(mm)  avant_le_suivant(mm)  reste<{vir(a.seuil, 0)}mm_apres(s)")
            for (n, deb, pic, avant, ret, ok) in L:
                print(f"  {n:4d}  {vir(deb):>7}  {vir(pic):>7}  {vir(avant):>20}  {vir(ret) if ret is not None else 'non':>15}"
                      + ("" if ok else "   (fin d'essai : pas de choc suivant, non compte)"))
    print("\nRESUME (ecart de la trace a la trajectoire, apres 5 s de suivi)")
    print(f"{'essai':34s} {'moyen':>6} {'max':>6} | {'pic moyen':>9} {'avant suivant':>13} {'revenus':>8} {'retour moyen':>12} | {'agit. w':>8}")
    for nom, dm, dx, r, _, ag in res:
        print(f"{nom[:34]:34s} {vir(dm):>6} {vir(dx):>6} | {vir(r['pic']):>9} {vir(r['avant']):>13} {str(r['revenus']) + '/' + str(r['n']):>8} "
              f"{(vir(r['retour']) + ' s') if r['retour'] is not None else '-':>12} | {vir(ag, 3):>8}")
    print("(mm ; « revenus » = chocs apres lesquels l'ecart repasse sous le seuil et y RESTE jusqu'au choc suivant ; « avant suivant » = ecart moyen sur les 0,5 s qui precedent le choc suivant ;")
    print(" le dernier choc, trop pres de la fin de l'essai pour laisser une periode entiere de retour, n'est pas compte ;")
    print(" agit. w = variation moyenne de la commande w d'un pas au suivant (rad/s), sur tout le suivi : plus elle monte, plus la commande est agitee)")
    if a.ressenti:
        print("(« evenement » = perturbation RESSENTIE par le robot, pas l'horaire du signal ; pic = ecart maximal jusqu'a l'evenement suivant ; "
              "« non compte » = moins de 2 s de recul apres la fin)")
    if a.fig:
        bandes = series[0][3] if a.ressenti else None
        figure([s[:3] for s in series], a.t0, a.periode, a.duree_choc, a.seuil, a.fig, bandes)
        print("figure :", a.fig)


if __name__ == "__main__":
    main()
