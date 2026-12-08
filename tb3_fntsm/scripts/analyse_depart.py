#!/usr/bin/env python3
"""
analyse_depart.py - ESSAI A DEPART DECALE : le robot demarre a quelques centimetres de sa trajectoire et doit la rejoindre.

Le noeud decale le DEBUT de la trajectoire par rapport au robot (-p start_dx / start_dy / start_dphi_deg, avec anchor:=robot).
Il n'y a alors aucune phase d'approche : le log commence directement en suivi, avec l'ecart demande. Ce script mesure ce que
fait chaque boucle interne (sans / fntsm / fntsm_dob) pour le resorber.

Ce qui est calcule pour chaque log (distances en mm, temps en s depuis le debut du suivi) :
  - ecart initial : au 1er pas, vu par le controleur (xe devant, ye a gauche, phie en cap) ; verifie que l'ecart demande a bien ete applique ;
  - « sur le point des » : premier instant apres lequel la distance du robot au POINT DE REFERENCE (celui qui avance sur la trajectoire)
    reste sous --seuil pendant --tenue s. C'est le bon critere : la distance a la TRACE ne convient pas au huit, dont deux branches se
    croisent au depart (un robot decale se retrouve deja sur l'autre branche) ;
  - plus grand ecart avant la convergence ; erreur moyenne au point de reference sur les --fenetre premieres secondes (cout du transitoire) ;
  - ensuite : moyenne et maximum de l'ecart de la trace a la trajectoire apres la convergence (si le souffleur a ete utilise, il y est) ;
  - effort, sur les --fenetre premieres secondes (et non jusqu'a la convergence : un pic peut survenir juste apres) : |w| maximal demande par la boucle
    externe (colonne wd du log) et |w| maximal ENVOYE au robot (colonne w_sent : boucle interne comprise), avec l'instant du pic.
Avec observateur (dh_v, dh_w dans le log) : les perturbations RESSENTIES, et si l'une commence PENDANT la convergence
(dans ce cas, l'observateur reagit a la convergence et non au souffleur : voir le message).

Limites a connaitre : la position vient de /odom (elle ne voit ni le glissement ni le patinage) ; l'ecart de depart, lui, est
impose par logiciel : il est exact et identique d'un essai a l'autre, contrairement au souffleur.

Tous les logs compares doivent avoir le MEME ecart de depart (le script le verifie).

SERIE COMPLETE (run_campagne.sh, cas loin10 / loin10_pousse / loin10_souffle) :
    python3 analyse_depart.py --dossier campagne_loin
  lit tous les <cas>__<config>__<bloc>.csv du dossier, et pour chaque essai : convergence, ecart de la trace APRES la convergence (moyenne, maximum),
  perturbations ressenties comptees a partir de --debut-pert (defaut 6 s : on laisse de cote le rattrapage du depart), et une DOSE de perturbation =
  integrale de |dh_w| sur la fenetre de perturbation (12 a 28 s), estimee HORS LIGNE (obs_hl.py) avec la meme definition pour TOUTES les
  configurations (la dose ne depend pas de la boucle interne). Elle sert a ne pas conclure d'une poussee plus forte pendant un essai que pendant un autre.
  Borne basse : l'estimation est plafonnee a 0,30 rad/s. Resume par (cas, configuration), puis surcout « avec perturbation - sans perturbation » par configuration.
  Le fichier poussees.csv (nombre de poussees noté a chaque essai) est lu s'il existe. --base prend 6 11 par defaut dans ce mode.

Usage :
    python3 analyse_depart.py sans.csv fntsm.csv fntsm_dob.csv --etiquettes sans fntsm fntsm_dob --fig depart.png
Options : --seuil 10 (mm) --tenue 1.0 (s) --fenetre 10 (s) --zoom 6 (s, vue de dessus) --base 9 12 (fenetre de bruit de l'observateur,
          a prendre APRES la convergence et SANS souffler dedans)
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyse_retour import ecart_trace, evenements_ressentis, par_evenement, vir  # noqa: E402


def lire_depart(path):
    toutes = list(csv.DictReader(open(path)))
    trk = [r for r in toutes if r["state"] == "TRACK"]
    if len(trk) < 100:
        raise SystemExit(f"{path} : seulement {len(trk)} lignes de suivi (essai interrompu ?)")
    n_appr = 0
    for r in toutes:
        if r["state"] == "TRACK":
            break
        n_appr += 1
    f = lambda k: np.array([float(r[k]) for r in trk])
    t = f("t")
    d = dict(t=t - t[0], x=f("x"), y=f("y"), phi=f("phi"), xr=f("xr"), yr=f("yr"), xe=f("xe"), ye=f("ye"), phie=f("phie"),
             v=f("v_cmd"), w=f("w_cmd"), n_appr=n_appr, dh=None, wd=None, w_env=None, v_env=None)
    if "wd" in trk[0] and "w_sent" in trk[0]:                 # log_extra:=true
        d["wd"], d["w_env"], d["v_env"] = f("wd"), f("w_sent"), f("v_sent")
    d["dh_src"] = None
    if "dh_w" in trk[0] and "dh_v" in trk[0]:
        d["dh"], d["dh_src"] = (f("dh_v"), f("dh_w")), "embarquee"
    if "v_meas" in trk[0] and "w_meas" in trk[0]:
        import obs_hl                                           # estimation recalculee depuis le log : sert aux essais sans observateur
        hv, hw = obs_hl.estimer_log(d["t"], f("v_cmd"), f("w_cmd"), f("v_meas"), f("w_meas"))
        d["dh_hl"] = (hv, hw)
    return d


def tenue(t, e, seuil, duree):
    """Premier instant t_i tel que e < seuil sur tout [t_i, t_i + duree] (fenetre entierement dans l'essai) ; None sinon."""
    mauvais = np.concatenate(([0], np.cumsum(e >= seuil)))
    for i in range(len(t)):
        if t[i] + duree > t[-1]:
            return None
        j = int(np.searchsorted(t, t[i] + duree, side="right"))
        if mauvais[j] - mauvais[i] == 0:
            return float(t[i])
    return None


def analyser(d, a):
    t = d["t"]
    P = np.column_stack((d["x"], d["y"]))
    R = np.column_stack((d["xr"], d["yr"]))
    e_pt = 1000.0 * np.hypot(R[:, 0] - P[:, 0], R[:, 1] - P[:, 1])
    d_tr = ecart_trace(P, R)
    tc = tenue(t, e_pt, a.seuil, a.tenue)
    fin = tc if tc is not None else t[-1]
    av = t <= fin
    ap = t > fin
    fen = t <= a.fenetre
    r = dict(e0=(1000.0 * d["xe"][0], 1000.0 * d["ye"][0], math.degrees(d["phie"][0])),
             tc=tc,
             pic=float(e_pt[av].max()),
             moy_fen=float(e_pt[fen].mean()),
             apres=(float(d_tr[ap].mean()), float(d_tr[ap].max())) if (tc is not None and ap.sum() > 5) else None,
             e_pt=e_pt, d_tr=d_tr, ressenti=None, effort=None)
    if d["wd"] is not None:
        iw, ie = int(np.argmax(np.abs(d["wd"][fen]))), int(np.argmax(np.abs(d["w_env"][fen])))
        r["effort"] = (float(abs(d["v_env"][fen]).max()), float(abs(d["wd"][fen][iw])), float(t[fen][iw]),
                       float(abs(d["w_env"][fen][ie])), float(t[fen][ie]))
    dh, src = d["dh"], d["dh_src"]
    if (a.hors_ligne or dh is None) and d.get("dh_hl") is not None:
        dh, src = d["dh_hl"], "hors ligne"
    if dh is not None:
        evs, sv, sw, bruit = evenements_ressentis(t, dh[0], dh[1], a.seuil_v, a.seuil_w, 0.5, 0.5, a.base[1], a.base[0])
        r["ressenti"] = (evs, sv, sw, bruit, src)
    return r


def figure(series, a, chemin):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ENC, ENC2, GRILLE = "#0b0b0b", "#52514e", "#e3e2dd"
    COUL = ["#2a78d6", "#eb6834", "#1baf7a"]                      # bleu, orange, aqua (palette validee, ordre fixe)
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.5, 4.3), dpi=160, gridspec_kw=dict(width_ratios=[1.35, 1]))
    fig.patch.set_facecolor("#fcfcfb")
    for z in (ax, bx):
        z.set_facecolor("#fcfcfb")
        for sp in ("top", "right"):
            z.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            z.spines[sp].set_color("#c9c8c2")
        z.tick_params(colors=ENC2, labelsize=8.5)
    tmax = max(s["d"]["t"][-1] for s in series)
    ax.axhline(a.seuil, color=ENC2, lw=0.8, ls=(0, (4, 3)), zorder=1)
    ax.text(tmax, a.seuil, f"seuil {vir(a.seuil, 0)} mm ", va="bottom", ha="right", fontsize=8, color=ENC2)
    for i, s in enumerate(series[:3]):
        ax.plot(s["d"]["t"], s["r"]["e_pt"], color=COUL[i], lw=1.6, label=s["nom"], zorder=3, solid_capstyle="round")
        tc = s["r"]["tc"]
        if tc is not None:
            j = int(np.searchsorted(s["d"]["t"], tc))
            ax.plot([tc], [s["r"]["e_pt"][j]], "o", ms=5.5, color=COUL[i], mec="#fcfcfb", mew=1.4, zorder=4)
    ax.set_xlim(0, tmax)
    ax.set_ylim(bottom=0)
    ax.set_xlabel("temps de suivi (s) ; point = « sur le point de référence »", color=ENC2, fontsize=9)
    ax.set_ylabel("distance au point de référence (mm)", color=ENC2, fontsize=9)
    ax.set_title("Rejoindre la trajectoire depuis un départ décalé", loc="left", fontsize=11, color=ENC, fontweight="bold")
    ax.grid(axis="y", color=GRILLE, lw=0.7)
    ax.set_axisbelow(True)
    if len(series) > 1:
        ax.legend(frameon=False, fontsize=9, loc="upper right", labelcolor=ENC)
    # vue de dessus : repere du robot au depart (x devant, y a gauche), cm, premieres secondes
    d0 = series[0]["d"]
    c, s_ = math.cos(d0["phi"][0]), math.sin(d0["phi"][0])
    ox, oy = d0["x"][0], d0["y"][0]
    tr = lambda X, Y: (100 * (c * (X - ox) + s_ * (Y - oy)), 100 * (-s_ * (X - ox) + c * (Y - oy)))
    m0 = d0["t"] <= a.zoom + 4.0
    rx, ry = tr(d0["xr"][m0], d0["yr"][m0])
    bx.plot(rx, ry, color="#8a8984", lw=1.2, zorder=2, label="trajectoire")
    xs, ys = [rx], [ry]
    for i, s in enumerate(series[:3]):
        dd = s["d"]
        m = dd["t"] <= a.zoom
        X, Y = tr(dd["x"][m], dd["y"][m])
        bx.plot(X, Y, color=COUL[i], lw=1.6, zorder=3)
        xs.append(X)
        ys.append(Y)
    bx.plot([0], [0], "o", color=ENC, ms=6, zorder=5)
    bx.annotate("départ du robot", (0, 0), xytext=(0, -16), textcoords="offset points", fontsize=8, color=ENC, ha="center")
    px, py = tr(d0["xr"][:1], d0["yr"][:1])
    bx.plot(px, py, "D", color="#8a8984", ms=6, zorder=5, mec="#fcfcfb", mew=1.2)
    bx.annotate("début de la trajectoire", (px[0], py[0]), xytext=(6, 6), textcoords="offset points", fontsize=8, color=ENC2)
    bx.set_aspect("equal", adjustable="box")
    ax_all, ay_all = np.concatenate(xs), np.concatenate(ys)
    marge = 3.0
    bx.set_xlim(ax_all.min() - marge, ax_all.max() + marge)
    bx.set_ylim(ay_all.min() - marge, ay_all.max() + marge)
    bx.set_xlabel("devant le robot (cm)", color=ENC2, fontsize=9)
    bx.set_ylabel("à gauche du robot (cm)", color=ENC2, fontsize=9)
    bx.set_title(f"Vue de dessus, {vir(a.zoom, 0)} premières secondes", loc="left", fontsize=11, color=ENC, fontweight="bold")
    bx.grid(color=GRILLE, lw=0.7)
    bx.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(chemin, facecolor=fig.get_facecolor())
    plt.close(fig)


def moy_sd(x):
    x = [v for v in x if v is not None and v == v]
    if not x:
        return None, None
    m = sum(x) / len(x)
    sd = math.sqrt(sum((v - m) ** 2 for v in x) / (len(x) - 1)) if len(x) > 1 else None
    return m, sd


def calculer_serie(a):
    """Lit tous les <cas>__<config>__<bloc>.csv loin10* d'un dossier et renvoie une liste de dictionnaires (un par essai ; voir les cles ci-dessous).
    Sert a `dossier` (tableaux) et a figures_presentation.py (figures)."""
    import glob
    import re
    motif = re.compile(r"^(loin10[a-z_0-9]*)__(sans|ff|fntsm|dob|fntsm_dob)__(\d+)\.csv$")
    fichiers = []
    for p in sorted(glob.glob(os.path.join(a.dossier, "*.csv"))):
        m = motif.match(os.path.basename(p))
        if m:
            fichiers.append((m.group(1), m.group(2), m.group(3), p))
    if not fichiers:
        raise SystemExit(f"{a.dossier} : aucun fichier loin10*__<config>__<bloc>.csv")
    npous = {}
    pc = os.path.join(a.dossier, "poussees.csv")
    if os.path.exists(pc):
        for r in csv.DictReader(open(pc)):
            npous[(r["cas"], r["config"], r["rep"])] = int(r["n_poussees"])
    a.hors_ligne = True                                          # meme definition de la perturbation ressentie pour toutes les configurations
    if list(a.base) == [9.0, 12.0]:
        a.base = [6.0, 11.0]
    lignes = []
    for cas, cfg, rep, p in fichiers:
        d = lire_depart(p)
        r = analyser(d, a)
        t = d["t"]
        evs = [(x, y) for x, y in r["ressenti"][0] if x >= a.debut_pert] if r["ressenti"] else None
        prec = [x for x, y in r["ressenti"][0] if x < a.debut_pert] if r["ressenti"] else []       # perturbations AVANT le debut du comptage
        dose = None
        mf = (t >= a.fenetre_pert[0]) & (t <= a.fenetre_pert[1])
        fen = (float(r["d_tr"][mf].mean()), float(r["d_tr"][mf].max())) if mf.any() else (None, None)    # ecart de la trace dans la fenetre de perturbation
        pics, inten, nrev = [], [], 0
        if evs and d.get("dh_hl") is not None:
            for (k_, deb_, pic_, avant_, ret_, comp_, fin_) in par_evenement(t, r["d_tr"], evs, a.seuil):
                pics.append(pic_)
                nrev += ret_ is not None
            for (deb_, fin_) in evs:
                mm = (t >= deb_) & (t <= fin_)
                inten.append(float(np.abs(d["dh_hl"][1][mm]).max()))
        if d.get("dh_hl") is not None:
            m = mf
            yy, tt = np.abs(d["dh_hl"][1][m]), t[m]
            dose = float(np.sum(0.5 * (yy[1:] + yy[:-1]) * np.diff(tt)))      # trapezes (np.trapz a disparu de numpy 2, np.trapezoid n'existe pas en numpy 1)
        lignes.append(dict(cas=cas, cfg=cfg, rep=rep, tc=r["tc"], e0=r["e0"], moy_fen=r["moy_fen"], apres=r["apres"], fen=fen,
                           nev=None if evs is None else len(evs), dose=dose, npous=npous.get((cas, cfg, rep)), nom=os.path.basename(p), prec=prec,
                           pic_ev=(sum(pics) / len(pics)) if pics else None, inten=(sum(inten) / len(inten)) if inten else None,
                           rev=(nrev, len(pics)) if pics else None, pics=pics))
    lignes.sort(key=lambda l: (l["cas"], ORDRE.index(l["cfg"]), l["rep"]))
    return lignes


ORDRE = ["sans", "ff", "fntsm", "dob", "fntsm_dob"]


def dossier(a):
    """Resume d'une serie (run_campagne.sh, cas loin10*) : un essai par ligne, puis par (cas, config), puis surcout de la perturbation."""
    lignes = calculer_serie(a)
    print(f"\nSERIE {a.dossier} : {len(lignes)} essais ; perturbations comptees a partir de {vir(a.debut_pert, 0)} s ; dose = integrale de |dh_w| de "
          f"{vir(a.fenetre_pert[0], 0)} a {vir(a.fenetre_pert[1], 0)} s (rad, estimation hors ligne) ; bruit de fond mesure de {vir(a.base[0], 0)} a {vir(a.base[1], 0)} s")
    print(f"\n{'essai':34s} {'conv.':>6} {'ensuite moy.':>12} {'max':>6} | {'fenetre moy.':>12} {'max':>6} | {'evenements':>10} {'dose':>6} {'poussees':>8} | {'avant ' + vir(a.debut_pert, 0) + ' s':>12}")
    for l in lignes:
        ap_ = l["apres"]
        print(f"{l['nom'][:-4][:34]:34s} {(vir(l['tc']) + ' s') if l['tc'] is not None else 'jamais':>6} "
              f"{vir(ap_[0]) if ap_ else '-':>12} {vir(ap_[1]) if ap_ else '-':>6} | "
              f"{vir(l['fen'][0]) if l['fen'][0] is not None else '-':>12} {vir(l['fen'][1]) if l['fen'][1] is not None else '-':>6} | "
              f"{l['nev'] if l['nev'] is not None else '-':>10} {vir(l['dose'], 2) if l['dose'] is not None else '-':>6} {l['npous'] if l['npous'] is not None else '-':>8} | "
              f"{(' '.join(vir(x) for x in l['prec']) + ' s') if l['prec'] else '-':>12}")
    groupes = {}
    for l in lignes:
        groupes.setdefault((l["cas"], l["cfg"]), []).append(l)
    print("\nPAR (CAS, CONFIGURATION) : moyenne (ecart-type) sur les blocs ; mm ; ensuite = ecart de la TRACE a la trajectoire apres la convergence")
    fw = f"{vir(a.fenetre_pert[0], 0)}-{vir(a.fenetre_pert[1], 0)} s"
    print(f"{'cas':16s} {'config':10s} {'n':>2} {'conv. (s)':>10} {'ensuite moy.':>14} {'ensuite max':>14} | {'moy. ' + fw:>16} {'max ' + fw:>16} | {'evenements':>11} {'dose (rad)':>11}")
    fmt = lambda m, s, nd=1: "-" if m is None else (f"{vir(m, nd)} ({vir(s, nd)})" if s is not None else f"{vir(m, nd)}")
    res = {}
    for (cas, cfg), g in sorted(groupes.items(), key=lambda kv: (kv[0][0], ORDRE.index(kv[0][1]))):
        tcm = moy_sd([l["tc"] for l in g])
        am = moy_sd([l["apres"][0] if l["apres"] else None for l in g])
        ax_ = moy_sd([l["apres"][1] if l["apres"] else None for l in g])
        nv = moy_sd([l["nev"] for l in g])
        ds = moy_sd([l["dose"] for l in g])
        fm = moy_sd([l["fen"][0] for l in g])
        fx = moy_sd([l["fen"][1] for l in g])
        pe = moy_sd([l["pic_ev"] for l in g])
        it = moy_sd([l["inten"] for l in g])
        rv = [l["rev"] for l in g if l["rev"]]
        res[(cas, cfg)] = dict(am=am[0], ax=ax_[0], ds=ds[0], fm=fm[0], fx=fx[0], pe=pe, it=it[0], rv=(sum(r_[0] for r_ in rv), sum(r_[1] for r_ in rv)) if rv else None)
        print(f"{cas:16s} {cfg:10s} {len(g):>2} {fmt(*tcm):>10} {fmt(*am):>14} {fmt(*ax_):>14} | {fmt(*fm):>16} {fmt(*fx):>16} | {fmt(*nv):>11} {fmt(*ds, 2):>11}")
    refcas = "loin10"
    for cas in sorted({c for c, _ in res if c != refcas}):
        print(f"\nSURCOUT DE LA PERTURBATION ({cas} moins {refcas}, meme configuration) : ecart apres convergence, mm")
        print(f"{'config':10s} {'ensuite moy.':>13} {'ensuite max':>12} | {'fenetre moy.':>13} {'fenetre max':>12} | {'dose (rad)':>11} {'surcout fenetre moy. par rad':>29}")
        for cfg in ORDRE:
            if (cas, cfg) in res and (refcas, cfg) in res:
                x, y = res[(cas, cfg)], res[(refcas, cfg)]
                dm = None if x["am"] is None or y["am"] is None else x["am"] - y["am"]
                dx = None if x["ax"] is None or y["ax"] is None else x["ax"] - y["ax"]
                fdm = None if x["fm"] is None or y["fm"] is None else x["fm"] - y["fm"]
                fdx = None if x["fx"] is None or y["fx"] is None else x["fx"] - y["fx"]
                par = None if fdm is None or not x["ds"] else fdm / x["ds"]
                sg = lambda v: ("+" if v is not None and v >= 0 else "") + vir(v)
                print(f"{cfg:10s} {sg(dm):>13} {sg(dx):>12} | {sg(fdm):>13} {sg(fdx):>12} | "
                      f"{vir(x['ds'], 2) if x['ds'] is not None else '-':>11} {vir(par) if par is not None else '-':>29}")
        print(f"\nPAR POUSSEE DETECTEE ({cas}) : pic = plus grand ecart de la trace entre le debut d'une perturbation et la suivante ; intensite = maximum de |dh_w| (plafonne a 0,30 rad/s)")
        print(f"{'config':10s} {'poussees detectees':>19} {'pic moyen (mm)':>16} {'intensite (rad/s)':>18} {'revenues sous ' + vir(a.seuil, 0) + ' mm':>20}")
        for cfg in ORDRE:
            if (cas, cfg) in res:
                x = res[(cas, cfg)]
                if x["rv"] is None:
                    continue
                print(f"{cfg:10s} {x['rv'][1]:>19} {fmt(*x['pe']):>16} {vir(x['it'], 2):>18} {str(x['rv'][0]) + ' / ' + str(x['rv'][1]):>20}")
    pr_ = [l for l in lignes if l["prec"]]
    print(f"\nPERTURBATIONS AVANT {vir(a.debut_pert, 0)} s (non comptees ci-dessus) : {len(pr_)} essai(s) sur {len(lignes)}. Le rattrapage du depart peut en produire une vers 3 a 4 s "
          "(fausse alerte de l'observateur, voir README) ; une perturbation vers 0,5 a 2 s, qui n'apparait pas dans les autres essais de la meme configuration, est un contact reel "
          "(le robot prend du retard sur le point de reference : « pic avant » nettement plus grand, convergence tardive). Ces essais faussent le rattrapage, pas la fenetre de perturbation.")
    print("\nFenetre = ecart de la trace pendant la seule fenetre de perturbation (sans le rattrapage ni le calme avant les poussees) : c'est la mesure qui dilue le moins.")
    print("« ensuite max » a un plancher de ~9 mm : juste apres la convergence, l'ecart est encore proche du seuil de 10 mm.")
    print("Lecture : « surcout » = ce que la perturbation ajoute a l'ecart de la trace ; « par rad » le rapporte a la dose estimee, pour ne pas favoriser une configuration")
    print("dont les poussees ont ete plus faibles. Les poussees au pied ne sont pas mesurees : la dose est une estimation (plafonnee a 0,30 rad/s), pas une force.")
    print("Peu de blocs : ne conclure que si l'ordre des configurations est le meme dans (presque) tous les blocs ; donner les ecarts-types, pas seulement les moyennes.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*", help="logs CSV du noeud (log_extra:=true)")
    ap.add_argument("--dossier", help="serie run_campagne.sh (cas loin10, loin10_pousse, loin10_souffle) : resume tous les essais du dossier")
    ap.add_argument("--debut-pert", type=float, default=6.0, help="avec --dossier : les perturbations ressenties avant cet instant (s) ne sont pas comptees (rattrapage du depart), defaut 6")
    ap.add_argument("--fenetre-pert", type=float, nargs=2, default=[12.0, 28.0], metavar=("T0", "T1"),
                    help="avec --dossier : fenetre (s de suivi) sur laquelle la dose de perturbation est integree, defaut 12 28")
    ap.add_argument("--etiquettes", nargs="*", help="un nom par log (defaut : le nom du fichier)")
    ap.add_argument("--seuil", type=float, default=10.0, help="seuil « sur la trajectoire » (mm), defaut 10")
    ap.add_argument("--tenue", type=float, default=1.0, help="duree pendant laquelle l'ecart doit rester sous le seuil (s), defaut 1,0")
    ap.add_argument("--fenetre", type=float, default=10.0, help="erreur moyenne sur les ... premieres secondes (s), defaut 10")
    ap.add_argument("--zoom", type=float, default=6.0, help="duree de la vue de dessus (s), defaut 6")
    ap.add_argument("--base", type=float, nargs=2, default=[9.0, 12.0], metavar=("T0", "T1"),
                    help="avec observateur : fenetre (s de suivi) ou le bruit de l'estimation est mesure, APRES la convergence et sans souffler ; defaut 9 12")
    ap.add_argument("--seuil-w", type=float, default=0.15, help="perturbation ressentie : seuil de |dh_w| (rad/s)")
    ap.add_argument("--seuil-v", type=float, default=0.03, help="perturbation ressentie : seuil de |dh_v| (m/s)")
    ap.add_argument("--hors-ligne", action="store_true",
                    help="estimation de perturbation recalculee depuis le log (obs_hl.py) POUR TOUS les essais, y compris ceux avec observateur : meme definition partout ; "
                         "les essais sans observateur (sans, fntsm) l'utilisent toujours. A valider d'abord : python3 obs_hl.py --valider <log fntsm_dob>")
    ap.add_argument("--fig", help="ecrit une figure PNG (3 essais au plus)")
    a = ap.parse_args()
    if a.dossier:
        dossier(a)
        return
    if not a.logs:
        ap.error("donner des logs, ou --dossier <serie>")
    noms = a.etiquettes if a.etiquettes else [os.path.basename(p) for p in a.logs]
    if len(noms) != len(a.logs):
        raise SystemExit("--etiquettes : autant de noms que de logs")
    series = []
    for path, nom in zip(a.logs, noms):
        d = lire_depart(path)
        r = analyser(d, a)
        series.append(dict(nom=nom, d=d, r=r, path=path))
    print(f"\nECART DE DEPART (vu par le controleur au 1er pas de suivi ; devant / gauche / cap)")
    for s in series:
        ex, ey, ep = s["r"]["e0"]
        txt = f"  {s['nom'][:30]:30s} {vir(ex):>6} mm devant, {vir(ey):>6} mm a gauche, {vir(ep):>6} deg"
        if s["d"]["n_appr"]:
            txt += (f"   !! {s['d']['n_appr']} lignes d'APPROCHE avant le suivi : le robot a ete ramene sur le depart "
                    "(mode hybrid sans start_dx/start_dy ?), l'ecart n'est pas celui de l'essai")
        print(txt)
    e0s = [s_["r"]["e0"] for s_ in series]
    if len(series) > 1 and (max(abs(e[0] - e0s[0][0]) for e in e0s) > 8 or max(abs(e[1] - e0s[0][1]) for e in e0s) > 8
                            or max(abs(e[2] - e0s[0][2]) for e in e0s) > 2):
        print("\n  !! les logs n'ont pas le meme ecart de depart : la comparaison n'est valable qu'a ecart egal, et la vue de dessus "
              "(trajectoire du 1er log) ne convient qu'au 1er.")
    print(f"\nCONVERGENCE (ecart sous {vir(a.seuil, 0)} mm pendant {vir(a.tenue)} s de suite)")
    print(f"{'essai':26s} {'sur le point':>12} {'pic avant':>9} {'moy. 0-' + vir(a.fenetre, 0) + ' s':>10} | "
          f"{'ensuite moy.':>12} {'ensuite max':>11} | {'|v| env.':>8} {'|w| ext.':>8} {'|w| env.':>8}")
    for s in series:
        r = s["r"]
        f_ = lambda x: (vir(x) + " s") if x is not None else "jamais"
        ap_ = r["apres"]
        print(f"{s['nom'][:26]:26s} {f_(r['tc']):>12} {vir(r['pic']):>9} {vir(r['moy_fen']):>10} | "
              f"{vir(ap_[0]) if ap_ else '-':>12} {vir(ap_[1]) if ap_ else '-':>11} | "
              + (f"{vir(r['effort'][0], 3):>8} {vir(r['effort'][1], 2):>8} {vir(r['effort'][3], 2):>8}" if r["effort"] else f"{'-':>8} {'-':>8} {'-':>8}"))
    print("(mm sauf indication ; « sur le point » = instant ou la distance au point de reference passe sous le seuil et y reste ; « pic avant » et")
    print(" « moy. » = distance au point de reference ; « ensuite » = ecart de la TRACE a la trajectoire apres la convergence (souffleur compris) ;")
    print(f" |v| m/s et |w| rad/s : maxima sur les {vir(a.fenetre, 0)} premieres secondes ; « ext. » = demande de la boucle externe, « env. » = envoye au robot, boucle interne comprise)")
    for s in series:
        e_ = s["r"]["effort"]
        if e_:
            print(f"  {s['nom'][:30]:30s} |w| externe max {vir(e_[1], 2)} rad/s a {vir(e_[2])} s ; |w| envoye max {vir(e_[3], 2)} rad/s a {vir(e_[4])} s"
                  + ("   (apres la convergence)" if s["r"]["tc"] is not None and e_[4] > s["r"]["tc"] else ""))
    for s in series:
        r = s["r"]
        if r["ressenti"] is None:
            continue
        evs, sv, sw, bruit, src = r["ressenti"]
        print(f"\n{s['nom']} : perturbations RESSENTIES (estimation {src}), bruit de fond mesure de {vir(a.base[0], 0)} a {vir(a.base[1], 0)} s "
              f"(mediane {vir(bruit[0], 3)}, max {vir(bruit[1], 3)} rad/s ; seuil |dh_w| > {vir(sw, 2)} rad/s)")
        if not evs:
            print("  aucune")
            continue
        tc = r["tc"]
        for k, (deb, fin) in enumerate(evs, 1):
            pend = tc is None or deb < tc
            print(f"  {k}: {vir(deb)} a {vir(fin)} s" + ("   <- PENDANT la convergence : l'observateur reagit au depart decale, "
                                                        "pas (seulement) au souffleur" if pend else ""))
    if a.fig:
        figure(series, a, a.fig)
        print("\nfigure :", a.fig)


if __name__ == "__main__":
    main()
