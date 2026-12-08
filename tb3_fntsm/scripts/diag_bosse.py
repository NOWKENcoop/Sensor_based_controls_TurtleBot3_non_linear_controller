#!/usr/bin/env python3
"""Diagnostic de la bosse d'erreur AVANT le premier choc (0 a T s).

Usage : python3 diag_bosse.py demo_cercle            (T = 5 s par defaut)
        python3 diag_bosse.py demo_cercle --fin 5 --rep 01

Pour chaque config, compare les essais `nominal` et `chocs_fort` : avant le
premier choc (t < 5 s) la consigne est identique dans les deux, donc toute
difference vient de l'essai lui-meme (position de depart, demarrage, glissement,
observateur...) et non de la perturbation.
"""
import argparse, csv, math, os

CFGS = ["sans", "fntsm", "fntsm_dob"]
CASES = ["nominal", "chocs_fort"]


def lire(p):
    L = list(csv.DictReader(open(p)))
    L = [r for r in L if r.get("state", "TRACK") == "TRACK"] or L
    t0 = float(L[0]["t"])
    out = {"t": [float(r["t"]) - t0 for r in L]}
    for k in ("xe", "ye", "phie", "v_cmd", "w_cmd", "v_meas", "w_meas", "dh_w"):
        if k in L[0]:
            out[k] = [float(r[k]) for r in L]
    return out


ORDRE = ["nominal", "chocs_fort", "loin10", "loin10_pousse", "souffle_libre", "loin10_souffle", "souffle_rafales"]


def roues_tous(dossier, rep):
    """Instant de demarrage des roues de tous les essais <cas>__<config>__<rep>.csv du dossier."""
    import re
    out = []
    for f in sorted(os.listdir(dossier)):
        m = re.match(r"^(.+)__(sans|ff|fntsm|dob|fntsm_dob)__" + re.escape(rep) + r"\.csv$", f)
        if not m:
            continue
        d = lire(os.path.join(dossier, f))
        if "v_meas" not in d:
            continue
        ts = [t for t, v in zip(d["t"], d["v_meas"]) if abs(v) > 0.02]
        out.append((m.group(1), m.group(2), ts[0] if ts else None, d["v_cmd"][0]))
    ck = lambda c: ORDRE.index(c) if c in ORDRE else len(ORDRE)
    ok = {"sans": 0, "ff": 1, "fntsm": 2, "dob": 3, "fntsm_dob": 4}
    return sorted(out, key=lambda x: (ck(x[0]), x[0], ok.get(x[1], 9)))


def resume(d, fin):
    idx = [i for i, t in enumerate(d["t"]) if t <= fin]
    e = [math.hypot(d["xe"][i], d["ye"][i]) * 1000 for i in idx]
    im = max(range(len(e)), key=e.__getitem__)
    s = {"e0": e[0], "emax": e[im], "tmax": d["t"][idx[im]],
         "xe": max(abs(d["xe"][i]) for i in idx) * 1000,
         "ye": max(abs(d["ye"][i]) for i in idx) * 1000,
         "phie": max(abs(d["phie"][i]) for i in idx) * 180 / math.pi}
    s["a_t"] = {k: e[min(range(len(idx)), key=lambda j: abs(d["t"][idx[j]] - k))]
                for k in (1, 2, 3, 4, 5) if k <= fin}
    if "w_meas" in d:
        s["dw"] = max(abs(d["w_meas"][i] - d["w_cmd"][i]) for i in idx)
        s["dv"] = max(abs(d["v_meas"][i] - d["v_cmd"][i]) for i in idx)
    if "dh_w" in d:
        j = min(idx, key=lambda i: d["dh_w"][i])
        s["dh_min"] = d["dh_w"][j]; s["dh_t"] = d["t"][j]
    if "v_meas" in d:
        ts = [d["t"][i] for i in range(len(d["t"])) if abs(d["v_meas"][i]) > 0.02]
        s["t_roues"] = ts[0] if ts else None
        s["v_cmd0"] = d["v_cmd"][0]
    s["n"] = len(idx)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dossier")
    ap.add_argument("--fin", type=float, default=5.0)
    ap.add_argument("--rep", default="01")
    a = ap.parse_args()
    R = {}
    for c in CASES:
        for g in CFGS:
            p = os.path.join(a.dossier, f"{c}__{g}__{a.rep}.csv")
            if os.path.exists(p):
                R[(c, g)] = resume(lire(p), a.fin)
    if not R:
        print("aucun fichier trouve dans", a.dossier); return
    print(f"Fenetre 0 -> {a.fin:g} s (avant le premier choc). Erreur = hypot(xe, ye) en mm.\n")
    h = (f"{'cas':<11}{'config':<10}{'err(0)':>7}{'max':>6}{'a t=':>7}"
         f"{'|xe|':>6}{'|ye|':>6}{'|phie|':>8}  err a 1/2/3/4/5 s")
    print(h); print("-" * len(h))
    for g in CFGS:
        for c in CASES:
            s = R.get((c, g))
            if not s: continue
            ts = " / ".join(f"{s['a_t'][k]:.0f}" for k in sorted(s["a_t"]))
            print(f"{c:<11}{g:<10}{s['e0']:>7.1f}{s['emax']:>6.1f}{s['tmax']:>6.1f}s"
                  f"{s['xe']:>6.1f}{s['ye']:>6.1f}{s['phie']:>7.2f}d  {ts}")
        print()
    extra = [(k, s) for k, s in R.items() if "dh_min" in s]
    if extra:
        print("Observateur : estimation de w la plus basse avant le choc")
        for (c, g), s in extra:
            print(f"  {c:<11}{g:<10} dh_w min = {s['dh_min']:+.3f} rad/s a t = {s['dh_t']:.2f} s")
        print()
    tous = roues_tous(a.dossier, a.rep)
    if tous:
        print("Demarrage des roues, TOUS les essais : 1er instant ou |v mesuree| > 0,02 m/s")
        n_tard = 0
        for c, g, tr, v0 in tous:
            tard = tr is None or tr > 0.7
            n_tard += tard
            trs = "jamais" if tr is None else f"{tr:.2f} s"
            print(f"  {c:<15}{g:<10} roues a {trs:<9} (v_cmd = {v0:.3f} m/s)" + ("   <-- DEMARRAGE TARDIF" if tard else ""))
        print(f"  -> {n_tard} essai(s) a demarrage tardif sur {len(tous)}\n")
    extra = [(k, s) for k, s in R.items() if "dw" in s]
    if extra:
        print("Reponse des roues : ecart max |mesure - commande| avant le choc")
        for (c, g), s in extra:
            print(f"  {c:<11}{g:<10} |dv| = {s['dv']:.3f} m/s   |dw| = {s['dw']:.3f} rad/s")
        print()
    print("Lecture : meme config, meme consigne avant 5 s. Si 'nominal' et 'chocs_fort'")
    print("ont la meme bosse -> transitoire de demarrage (pas la perturbation).")
    print("Si seul 'chocs_fort' l'a -> evenement propre a cet essai (robot touche, mal pose...).")


if __name__ == "__main__":
    main()
