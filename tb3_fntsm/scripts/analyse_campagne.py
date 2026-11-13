#!/usr/bin/env python3
"""
analyse_campagne.py - statistiques d'une campagne d'essais repetes (voir run_campagne.sh).

Entree : un dossier de logs nommes  <cas>__<config>__<rep>.csv   (ex. gain_w__fntsm_dob__03.csv)
  cas    : nominal | biais_w | gain_w | gain_v | choc_w
  config : sans | ff | fntsm | dob | fntsm_dob          (parametre inner_loop du noeud, sans = none)
  rep    : numero du bloc (les configurations d'un meme bloc sont comparees par paires)
Chaque log doit avoir les colonnes supplementaires (log_extra:=true) : v_meas, w_meas, vd, wd.

Metriques par essai (phase TRACK, temps compte depuis l'engagement ; fenetre de mesure propre a chaque cas) :
  err    : erreur de position LOGGEE (mm), moyenne sur la fenetre. Elle utilise la pose /odom VIEILLIE (age non
           mesure) : avec un controleur qui compense bien, elle SOUS-ESTIME l'erreur reelle.
  err_c  : meme erreur, la pose etant avancee de  age x v_meas  le long du cap (age suppose, --age, 0,04 s par
           defaut). Valide sur simulation (verite connue) : 6,7 / 4,9 mm contre 6,6 / 4,8 mm reels. Tres sensible
           a l'age suppose -> le tableau de sensibilite (--ages) est a citer avec elle.
  effet  : deviation de VITESSE due a la perturbation = moyenne(mesure - consigne Kanayama) dans la fenetre moins
           cette meme moyenne avant la fenetre (axe w pour biais_w / gain_w / choc_w, axe v pour gain_v).
           Independante de l'age de la pose /odom.
  rug_v, rug_w : agitation de la commande (variation moyenne d'un pas au suivant).
  dh     : perturbation estimee par l'observateur (colonnes dh_v, dh_w) : moyenne dans la fenetre.
  fer_odom : ecart de fermeture ODOMETRIQUE (mm) = distance entre la pose de depart et la pose finale lue sur /odom
           apres l'arret (fichier odom_final.csv ecrit par run_campagne.sh) ; n'a de sens qu'avec 3 tours entiers.
  fer_sol  : meme ecart MESURE AU SOL au ruban (fichier ecarts_sol.csv : cas,config,rep,ecart_mm, rempli a la main).
           fer_sol - fer_odom = glissement cumule que l'odometrie ne voit pas.

Statistiques : moyenne, ecart-type, intervalle de confiance a 95 % (loi de Student) par (cas, config) ;
comparaisons PAR PAIRES (meme bloc) : difference moyenne et son IC95, variation en %, nombre de paires ou la
configuration est meilleure. Aucune p-valeur : avec 3 a 5 repetitions, l'IC et le comptage des paires sont plus
honnetes. "IC exclut 0" = l'effet est distinguable du hasard a 95 % ; ce n'est PAS une preuve de causalite
(un seul robot, un seul sol, une seule session).

Usage :  python3 analyse_campagne.py campagne/
         python3 analyse_campagne.py campagne/ --age 0.04 --ages 0,0.04,0.08 --fig docs/figures/fig_campagne
"""
import argparse
import csv
import glob
import math
import os
import re
from collections import defaultdict

CASES = {   # nom : (t0, t1 de la fenetre de mesure [s de suivi], axe de l'effet, fenetre de l'effet, description)
    "nominal": (2.0, None, None, None, "aucune perturbation (le transitoire d'engagement de 2 s est exclu)"),
    "biais_w": (10.0, 25.0, "w", (10.0, 25.0), "biais +0,06 rad/s sur w de 10 a 25 s"),
    "gain_w": (10.0, None, "w", (10.0, None), "gain angulaire x0,8 a partir de 10 s"),
    "gain_v": (10.0, None, "v", (10.0, None), "gain lineaire x0,8 a partir de 10 s"),
    "choc_w": (15.0, 25.0, "w", (15.0, 15.6), "choc +0,3 rad/s sur w pendant 0,6 s a 15 s (erreur sur 15-25 s)"),
    # perturbations PHYSIQUES (etape 10) : aucune perturbation logicielle ; effet = deficit moyen de vitesse lineaire
    "charge": (2.0, None, "v", (2.0, None), "charge ajoutee fixee sur le robot (perturbation physique)"),
    "tapis": (2.0, None, "v", (2.0, None), "bande de tapis sur le cercle (perturbation physique)"),
    "seuil": (2.0, None, "v", (2.0, None), "seuil de 3 a 5 mm en travers du cercle (perturbation physique)"),
}
CFG_ORDER = ["sans", "ff", "fntsm", "dob", "fntsm_dob"]
CFG_LABEL = {"sans": "sans", "ff": "inversion\nseule", "fntsm": "FNTSM", "dob": "observateur\nseul",
             "fntsm_dob": "FNTSM +\nobservateur"}
T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228,
       11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093,
       20: 2.086, 25: 2.060, 30: 2.042}


def t95(df):
    if df < 1:
        return float("nan")
    if df in T95:
        return T95[df]
    keys = sorted(T95)
    for k in keys:
        if k > df:
            return T95[k]
    return 1.96


def mean(x):
    return sum(x) / len(x) if x else float("nan")


def sd(x):
    if len(x) < 2:
        return float("nan")
    m = mean(x)
    return math.sqrt(sum((a - m) ** 2 for a in x) / (len(x) - 1))


def ci(x):
    """demi-largeur de l'IC95 de la moyenne"""
    if len(x) < 2:
        return float("nan")
    return t95(len(x) - 1) * sd(x) / math.sqrt(len(x))


def fmt(x, nd=1):
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}".replace(".", ",")


def sgn(x, nd=3):
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:+.{nd}f}".replace(".", ",")


def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "TRACK"]
    if len(rows) < 100:
        raise ValueError(f"{os.path.basename(path)} : seulement {len(rows)} lignes TRACK (essai interrompu ?)")
    if "v_meas" not in rows[0]:
        raise ValueError(f"{os.path.basename(path)} : colonnes v_meas/w_meas absentes (lancer avec log_extra:=true)")
    t0 = float(rows[0]["t"])
    d = {"x0": float(rows[0]["x"]), "y0": float(rows[0]["y"])}
    d.update({k: [] for k in ("t", "x", "y", "phi", "xr", "yr", "e", "vd", "wd", "vm", "wm", "v", "w")})
    for r in rows:
        d["t"].append(float(r["t"]) - t0)
        d["x"].append(float(r["x"])); d["y"].append(float(r["y"])); d["phi"].append(float(r["phi"]))
        d["xr"].append(float(r["xr"])); d["yr"].append(float(r["yr"]))
        d["e"].append(1000 * math.hypot(float(r["xe"]), float(r["ye"])))
        d["vd"].append(float(r["vd"])); d["wd"].append(float(r["wd"]))
        d["vm"].append(float(r["v_meas"])); d["wm"].append(float(r["w_meas"]))
        d["v"].append(float(r["v_cmd"])); d["w"].append(float(r["w_cmd"]))
    if "dh_w" in rows[0]:
        d["dh_v"] = [float(r["dh_v"]) for r in rows]
        d["dh_w"] = [float(r["dh_w"]) for r in rows]
    return d


def window(d, t0, t1):
    t1 = float("inf") if t1 is None else t1
    return [i for i, t in enumerate(d["t"]) if t0 <= t < t1]


def err_corrected(d, idx, age):
    out = []
    for i in idx:
        xt = d["x"][i] + d["vm"][i] * age * math.cos(d["phi"][i])
        yt = d["y"][i] + d["vm"][i] * age * math.sin(d["phi"][i])
        out.append(1000 * math.hypot(d["xr"][i] - xt, d["yr"][i] - yt))
    return mean(out)


def metrics(d, case, age, ages):
    t0, t1, axe, wfx, _ = CASES[case]
    idx = window(d, t0, t1)
    if len(idx) < 20:
        raise ValueError("fenetre de mesure trop courte")
    m = {"err": mean([d["e"][i] for i in idx]), "err_c": err_corrected(d, idx, age)}
    for a in ages:
        m[f"err_c@{a:g}"] = err_corrected(d, idx, a)
    m["rug_v"] = mean([abs(a - b) for a, b in zip(d["v"], d["v"][1:])])
    m["rug_w"] = mean([abs(a - b) for a, b in zip(d["w"], d["w"][1:])])
    m["effet"] = float("nan")
    if axe:
        mk, dk = ("wm", "wd") if axe == "w" else ("vm", "vd")
        win = window(d, *wfx)
        pre = window(d, 2.0, t0)
        if win:
            base = mean([d[mk][i] - d[dk][i] for i in pre]) if pre else 0.0     # pas de reference avant : 0
            m["effet"] = mean([d[mk][i] - d[dk][i] for i in win]) - base
    m["x0"], m["y0"] = d["x0"], d["y0"]
    m["fer_odom"] = m["fer_sol"] = float("nan")
    m["aeffet"] = abs(m["effet"])                         # amplitude, pour les comparaisons (plus petit = meilleur)
    m["dh"] = float("nan")
    if "dh_w" in d and axe:
        k = "dh_w" if axe == "w" else "dh_v"
        win = window(d, *wfx)
        m["dh"] = mean([d[k][i] for i in win]) if win else float("nan")
    return m


def collect(folder, age, ages):
    runs = {}                                           # (cas, config, rep) -> metriques
    skipped = []
    for f in sorted(glob.glob(os.path.join(folder, "*.csv"))):
        mt = re.match(r"^(?P<cas>[a-z_]+?)__(?P<cfg>[a-z_]+?)__(?P<rep>\d+)\.csv$", os.path.basename(f))
        if not mt or mt["cas"] not in CASES or mt["cfg"] not in CFG_ORDER:
            continue
        try:
            runs[(mt["cas"], mt["cfg"], int(mt["rep"]))] = metrics(load(f), mt["cas"], age, ages)
        except (ValueError, KeyError) as ex:
            skipped.append(str(ex))
    def table(name):
        p_ = os.path.join(folder, name)
        out = {}
        if os.path.exists(p_):
            for r in csv.reader(open(p_)):
                if len(r) >= 4 and r[2].strip().isdigit():
                    out[(r[0].strip(), r[1].strip(), int(r[2]))] = r[3:]
        return out
    for key, v in table("odom_final.csv").items():
        if key in runs and len(v) >= 2:
            try:
                runs[key]["fer_odom"] = 1000 * math.hypot(float(v[0]) - runs[key]["x0"], float(v[1]) - runs[key]["y0"])
            except ValueError:
                pass
    for key, v in table("ecarts_sol.csv").items():
        if key in runs:
            try:
                runs[key]["fer_sol"] = float(v[0])
            except ValueError:
                pass
    return runs, skipped


def group(runs, key):
    g = defaultdict(list)
    for (c, cfg, rep), m in runs.items():
        if not math.isnan(m[key]):
            g[(c, cfg)].append((rep, m[key]))
    return g


def summary_table(runs, key, title, nd, signed=False):
    g = group(runs, key)
    cases = [c for c in CASES if any(k[0] == c for k in g)]
    if not cases:
        return
    print(f"\n{title}")
    print(f"{'cas':9s} {'config':10s} {'n':>2s} {'moyenne':>9s} {'ecart-type':>10s} {'IC95 (+/-)':>10s} {'min':>8s} {'max':>8s}")
    f = sgn if signed else fmt
    for c in cases:
        for cfg in CFG_ORDER:
            if (c, cfg) not in g:
                continue
            v = [x for _, x in g[(c, cfg)]]
            print(f"{c:9s} {cfg:10s} {len(v):2d} {f(mean(v), nd):>9s} {f(sd(v), nd).lstrip('+'):>10s} "
                  f"{f(ci(v), nd).lstrip('+'):>10s} {f(min(v), nd):>8s} {f(max(v), nd):>8s}")


PAIRS = [("fntsm", "sans"), ("fntsm_dob", "sans"), ("dob", "sans"), ("ff", "sans"),
         ("fntsm_dob", "fntsm"), ("dob", "fntsm")]


def paired_table(runs, key, title, nd):
    g = group(runs, key)
    out = []
    for c in CASES:
        for a, b in PAIRS:
            da = {rep: x for rep, x in g.get((c, a), [])}
            db = {rep: x for rep, x in g.get((c, b), [])}
            reps = sorted(set(da) & set(db))
            if len(reps) < 2:
                continue
            diff = [da[r] - db[r] for r in reps]
            m, h = mean(diff), ci(diff)
            base = mean([db[r] for r in reps])
            out.append((c, a, b, len(reps), m, h, 100 * m / base if base else float("nan"),
                        sum(1 for x in diff if x < 0), abs(m) > h))
    if not out:
        return []
    print(f"\n{title}")
    print(f"{'cas':9s} {'comparaison':22s} {'paires':>6s} {'diff moy':>9s} {'IC95 (+/-)':>10s} {'variation':>9s} "
          f"{'meilleur':>9s}  IC exclut 0")
    for c, a, b, n, m, h, pc, nb, ex in out:
        print(f"{c:9s} {a + ' - ' + b:22s} {n:6d} {sgn(m, nd):>9s} {fmt(h, nd):>10s} {fmt(pc, 0) + ' %':>9s} "
              f"{nb:>4d}/{n:<4d}  {'oui' if ex else 'non'}")
    return out


def sensibilite(runs, ages):
    print("\nSENSIBILITE DE L'ERREUR CORRIGEE A L'AGE SUPPOSE DE LA POSE /odom (mm, moyenne des essais)")
    print(f"{'cas':9s} {'config':10s} " + " ".join(f"{'age ' + format(a * 1000, '.0f') + ' ms':>10s}" for a in ages))
    for c in CASES:
        for cfg in CFG_ORDER:
            vals = []
            for a in ages:
                v = [m[f"err_c@{a:g}"] for (cc, ff, _), m in runs.items() if cc == c and ff == cfg]
                vals.append(mean(v) if v else float("nan"))
            if all(math.isnan(x) for x in vals):
                continue
            print(f"{c:9s} {cfg:10s} " + " ".join(f"{fmt(x, 1):>10s}" for x in vals))
    print("(age 0 = erreur loggee ; l'age reel n'est pas mesure : si l'ordre des configurations change avec l'age,\n"
          " la conclusion sur l'erreur de position est fragile et seule la deviation de vitesse est probante)")


def write_csv(runs, folder):
    p = os.path.join(folder, "resume_essais.csv")
    keys = ["err", "err_c", "effet", "aeffet", "rug_v", "rug_w", "dh", "fer_odom", "fer_sol"]
    with open(p, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cas", "config", "rep"] + keys)
        for (c, cfg, rep), m in sorted(runs.items()):
            w.writerow([c, cfg, rep] + [f"{m[k]:.5f}" for k in keys])
    return p


def figure(runs, key, ylabel, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    COL = {"sans": "#eb6834", "ff": "#52514e", "fntsm": "#2a78d6", "dob": "#6250d6", "fntsm_dob": "#1baf7a"}
    SURF, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
    g = group(runs, key)
    cases = [c for c in CASES if any(k[0] == c for k in g)]
    if not cases:
        return None
    n = len(cases)
    cols = min(n, 3)
    rows = math.ceil(n / cols)
    fig, axs = plt.subplots(rows, cols, figsize=(4.6 * cols, 3.9 * rows), facecolor=SURF, squeeze=False)
    for ax in axs.ravel():
        ax.set_visible(False)
    for k, c in enumerate(cases):
        ax = axs[k // cols][k % cols]
        ax.set_visible(True)
        ax.set_facecolor(SURF)
        cfgs = [cfg for cfg in CFG_ORDER if (c, cfg) in g]
        for j, cfg in enumerate(cfgs):
            v = [x for _, x in g[(c, cfg)]]
            m, h = mean(v), ci(v)
            xs = [j + (i - (len(v) - 1) / 2) * 0.07 for i in range(len(v))]
            ax.scatter(xs, sorted(v), s=34, color=COL[cfg], edgecolor=SURF, linewidth=1.2, zorder=3, alpha=0.95)
            ax.plot([j - 0.28, j + 0.28], [m, m], color=COL[cfg], lw=2.4, zorder=4, solid_capstyle="round")
            if not math.isnan(h):
                ax.plot([j, j], [m - h, m + h], color=COL[cfg], lw=1.4, zorder=2)
                for yy in (m - h, m + h):
                    ax.plot([j - 0.08, j + 0.08], [yy, yy], color=COL[cfg], lw=1.4, zorder=2)
            ax.text(j + 0.32, m, fmt(m, 1), color=INK2, fontsize=8.5, va="center")
        ax.set_xticks(range(len(cfgs)))
        ax.set_xticklabels([CFG_LABEL[c_] for c_ in cfgs], fontsize=8.5, color=INK2)
        ax.set_xlim(-0.6, len(cfgs) - 0.2)
        ax.set_title(f"{c.replace('_', ' ')}", fontsize=10.5, color=INK, loc="left", fontweight="bold")
        ax.set_ylabel(ylabel if k % cols == 0 else "", fontsize=9, color=INK2)
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for s_ in ("top", "right", "left"):
            ax.spines[s_].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.tick_params(axis="y", colors=INK2, labelsize=8.5, length=0)
        ax.tick_params(axis="x", length=0)
        lo, hi = ax.get_ylim()
        ax.set_ylim(min(lo, 0) if key != "effet" else lo, hi)
    fig.suptitle(title, fontsize=11, color=INK, x=0.01, ha="left", y=1.0)
    fig.text(0.01, -0.01, "un point = un essai ; trait epais = moyenne ; barre = IC 95 % (Student)",
             fontsize=8.5, color=INK2, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight", facecolor=SURF)
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dossier")
    ap.add_argument("--age", type=float, default=0.04, help="age suppose de la pose /odom pour err_c (s)")
    ap.add_argument("--ages", default="0,0.04,0.08", help="ages du tableau de sensibilite (s), separes par des virgules")
    ap.add_argument("--fig", default=None, help="prefixe des figures (ex. docs/figures/fig_campagne)")
    a = ap.parse_args()
    ages = [float(x) for x in a.ages.split(",")]
    runs, skipped = collect(a.dossier, a.age, ages)
    if not runs:
        raise SystemExit(f"aucun essai exploitable dans {a.dossier}")
    for s in skipped:
        print("IGNORE :", s)
    nb = defaultdict(int)
    for (c, cfg, rep) in runs:
        nb[(c, cfg)] += 1
    print(f"{len(runs)} essais lus dans {a.dossier} ; repetitions par (cas, config) : "
          + ", ".join(f"{c}/{cfg}={n}" for (c, cfg), n in sorted(nb.items())))
    for c in CASES:
        if any(k[0] == c for k in nb):
            print(f"  {c:8s}: {CASES[c][4]}")
    summary_table(runs, "err", "ERREUR DE POSITION LOGGEE (mm) - pose /odom vieillie, sous-estime l'erreur reelle", 1)
    summary_table(runs, "err_c", f"ERREUR DE POSITION CORRIGEE de l'age (age suppose {a.age * 1000:.0f} ms), mm", 1)
    summary_table(runs, "effet", "DEVIATION DE VITESSE due a la perturbation (rad/s pour w, m/s pour v) - independante de l'age", 3, True)
    summary_table(runs, "rug_w", "AGITATION de la commande w (rad/s par pas)", 4)
    summary_table(runs, "dh", "PERTURBATION ESTIMEE par l'observateur (moyenne sur la fenetre ; vrai biais = +0,06 rad/s)", 3, True)
    summary_table(runs, "fer_odom", "ECART DE FERMETURE ODOMETRIQUE (mm, 3 tours : depart -> arret)", 1)
    summary_table(runs, "fer_sol", "ECART DE FERMETURE MESURE AU SOL (mm, ruban) - la difference avec la ligne precedente est le glissement non vu", 1)
    pe = paired_table(runs, "err", "COMPARAISONS PAR PAIRES - erreur loggee (mm)", 1)
    pc = paired_table(runs, "err_c", "COMPARAISONS PAR PAIRES - erreur corrigee de l'age (mm)", 1)
    paired_table(runs, "aeffet", "COMPARAISONS PAR PAIRES - amplitude de la deviation de vitesse (|effet|, plus petit = meilleur)", 3)
    sensibilite(runs, ages)
    print("\nfichier :", write_csv(runs, a.dossier))
    if a.fig:
        os.makedirs(os.path.dirname(os.path.abspath(a.fig)), exist_ok=True)
        for key, yl, ttl, suf in (("err_c", "erreur de position corrigée (mm)",
                                   f"Erreur de position, pose corrigée de l'âge ({a.age * 1000:.0f} ms supposés)", "_erreur"),
                                  ("effet", "déviation de vitesse (rad/s ou m/s)",
                                   "Déviation de vitesse causée par la perturbation (0 = rejet complet)", "_effet")):
            p = figure(runs, key, yl, a.fig + suf + ".png", ttl)
            if p:
                print("figure :", p)


if __name__ == "__main__":
    main()
