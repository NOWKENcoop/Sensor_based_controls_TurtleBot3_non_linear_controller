#!/usr/bin/env python3
"""
Phase 2 - Etape 2.2 : boucle interne seule (sans ROS).

Plante : modele du second ordre de l'article, eq. (11), pour v et pour w :
    m  v_ddot = a1 u1 - b1 v_dot - z1 v + d1
    I  w_ddot = a2 u2 - b2 w_dot - z2 w + d2
Controleurs :
    FNTSM : eq. (18),(23),(24),(25), gains de la Remarque 1
    NTSM  : eq. (48) (comparaison), avec le SIGNE CORRIGE (voir README / rapport)
Pas de commande Ts = 0.01 s (comme l'article), plante integree au pas Ts/10.

Usage :
    python3 inner_loop_sim.py                  # 3 scenarios, FNTSM vs NTSM
    python3 inner_loop_sim.py --shock 3        # amplitude du choc (defaut 3 = borne d)
    python3 inner_loop_sim.py --noise 0.01     # bruit de mesure sur v et w
    python3 inner_loop_sim.py --ntsm-sign paper   # signe litteral de l'eq. (48)
"""
import argparse
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

TS = 0.01          # periode de commande (s)
SUB = 10           # sous-pas de la plante par periode de commande


def sig(p, q):
    return np.sign(p) * np.abs(p) ** q


def sigl(p, q, delta):
    """sig(p)^q, remplace par la droite p*delta^(q-1) pour |p| < delta (continue en delta).
    delta = 0 -> sig(p)^q d'origine. Supprime la pente infinie en 0 (q < 1)."""
    if delta <= 0:
        return sig(p, q)
    return p * delta ** (q - 1) if abs(p) < delta else sig(p, q)


SMOOTH = {"de": 0.0, "s": 0.0}   # seuils de lissage (0 = loi de l'article)


# ----------------------------------------------------------------------------
# Parametres (Table 1 + eq. (12) + Remarques 1 et 2 de l'article)
# ----------------------------------------------------------------------------
PAR = {
    "v": dict(mh=4.5, al=57.14, bh=72.0, zh=326.0, mbar=2.0, bb=5.0, zb=17.0, db=3.0,
              lam=0.015, gam=5 / 3, rho=0.8, c1=0.138, c2=0.281, B=2.9, Delta=0.2),
    "w": dict(mh=0.56, al=10.74, bh=9.0, zh=12.0, mbar=1.4, bb=0.6, zb=0.9, db=3.0,
              lam=0.009, gam=5 / 3, rho=0.8, c1=0.359, c2=0.734, B=7.4, Delta=0.04),
}


class DerivEstimator:
    """Derivee filtree : a_hat = (x - y)/tau avec y' = (x - y)/tau."""
    def __init__(self, x0, tau=0.02):
        self.y, self.tau = x0, tau

    def step(self, x):
        d = (x - self.y) / self.tau
        self.y += TS / self.tau * (x - self.y)
        return d


def controller(kind, p, ref, meas, ntsm_sign="fixed"):
    """Retourne la tension u (eq. 25 ou 48) et la surface s."""
    vd, dvd, ddvd = ref            # consigne, sa derivee, sa derivee seconde
    v, a = meas                    # vitesse et acceleration mesurees
    e, de = v - vd, a - dvd
    lam, gam = p["lam"], p["gam"]
    s = e + lam * sig(de, gam)
    u_eq = (-p["mh"] / (lam * gam * p["al"]) * sigl(de, 2 - gam, SMOOTH["de"])
            + p["mh"] / p["al"] * ddvd + p["bh"] / p["al"] * a + p["zh"] / p["al"] * v)
    if kind == "fntsm":
        eps_bar = p["bb"] * abs(a) + p["zb"] * abs(v) + p["db"]
        bracket = ((p["mbar"] - 1) * abs(ddvd - sigl(de, 2 - gam, SMOOTH["de"]) / (lam * gam))
                   + eps_bar / p["mh"])
        k1, k2 = p["c1"] * bracket, p["c2"] * bracket
        u_r = -p["mh"] * (k1 * s + k2 * sigl(s, p["rho"], SMOOTH["s"]))
        return u_eq + u_r, s
    # NTSM a couche limite
    sat = np.clip(s / p["Delta"], -1, 1)
    if ntsm_sign == "paper":
        return u_eq - (-p["B"]) * sat, s     # eq. (48) litterale : B negatif
    return u_eq - p["B"] * sat, s            # signe stabilisant


def plant_deriv(x, u, d, tp):
    """x = [v, a] ; renvoie [v', a']."""
    v, a = x
    return np.array([a, (tp["al"] * u - tp["b"] * a - tp["z"] * v + d) / tp["m"]])


def make_true_plant(p, mass_ratio, unc):
    """Plante vraie, DANS l'ensemble d'incertitude (12)."""
    return dict(al=p["al"], m=p["mh"] * mass_ratio,
                b=p["bh"] + unc * p["bb"], z=p["zh"] - unc * p["zb"])


def refs(t):
    f = 2 * np.pi * 0.2
    v = (0.025 * np.sin(f * t) + 0.575, 0.025 * f * np.cos(f * t),
         -0.025 * f ** 2 * np.sin(f * t))
    w = (0.1 * np.sin(f * t) + 1.2, 0.1 * f * np.cos(f * t), -0.1 * f ** 2 * np.sin(f * t))
    return v, w


def run(kind, T, mass_ratio, shock_amp, shock_t0, unc, noise, dotmode, ntsm_sign, seed=0):
    rng = np.random.default_rng(seed)
    n = int(round(T / TS))
    tp = {"v": make_true_plant(PAR["v"], mass_ratio, unc),
          "w": make_true_plant(PAR["w"], mass_ratio, unc)}
    (rv, rw) = refs(0.0)
    x = {"v": np.array([rv[0], rv[1]]), "w": np.array([rw[0], rw[1]])}
    est = {"v": DerivEstimator(rv[0]), "w": DerivEstimator(rw[0])}
    out = {k: np.zeros(n) for k in ["t", "ev", "ew", "u1", "u2"]}
    for i in range(n):
        t = i * TS
        rv, rw = refs(t)
        u = {}
        for ax, r in (("v", rv), ("w", rw)):
            vm = x[ax][0] + (noise * rng.standard_normal() if noise else 0.0)
            if dotmode == "exact" and not noise:
                am = x[ax][1]
            else:
                am = est[ax].step(vm)
            u[ax], _ = controller(kind, PAR[ax], r, (vm, am), ntsm_sign)
        d = shock_amp if (shock_t0 <= t < shock_t0 + 0.2) else 0.0
        for _ in range(SUB):
            h = TS / SUB
            for ax in ("v", "w"):
                f = lambda z: plant_deriv(z, u[ax], d, tp[ax])
                k1 = f(x[ax]); k2 = f(x[ax] + h / 2 * k1)
                k3 = f(x[ax] + h / 2 * k2); k4 = f(x[ax] + h * k3)
                x[ax] = x[ax] + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        out["t"][i] = t
        out["ev"][i] = x["v"][0] - rv[0]
        out["ew"][i] = x["w"][0] - rw[0]
        out["u1"][i], out["u2"][i] = u["v"], u["w"]
    return out


def settling(t, e, t_start, band):
    """Premier instant apres t_start a partir duquel |e| reste < band."""
    m = t >= t_start
    tt, ee = t[m], np.abs(e[m])
    bad = np.where(ee > band)[0]
    if len(bad) == 0:
        return 0.0
    if bad[-1] + 1 >= len(tt):
        return float("nan")
    return tt[bad[-1] + 1] - t_start


def metrics(o, shock_t0=None):
    m = {"max|ev| (m/s)": np.max(np.abs(o["ev"])), "max|ew| (rad/s)": np.max(np.abs(o["ew"])),
         "rms ev": np.sqrt(np.mean(o["ev"] ** 2)), "rms ew": np.sqrt(np.mean(o["ew"] ** 2)),
         "var u1 (V/pas)": np.mean(np.abs(np.diff(o["u1"]))),
         "var u2 (V/pas)": np.mean(np.abs(np.diff(o["u2"])))}
    if shock_t0 is not None:
        t = o["t"]
        m["t_etab v (s)"] = settling(t, o["ev"], shock_t0 + 0.2, 0.01)
        m["t_etab w (s)"] = settling(t, o["ew"], shock_t0 + 0.2, 0.05)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--T", type=float, default=4.0)
    ap.add_argument("--shock", type=float, default=3.0, help="amplitude du choc sur d1 et d2")
    ap.add_argument("--shock-t0", type=float, default=1.0)
    ap.add_argument("--unc", type=float, default=0.8, help="fraction de la borne (beta, zeta)")
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--dot", choices=["exact", "filtered"], default="exact")
    ap.add_argument("--ntsm-sign", choices=["fixed", "paper"], default="fixed")
    ap.add_argument("--ts", type=float, default=0.01, help="periode de commande (s)")
    ap.add_argument("--smooth-de", type=float, default=0.0,
                    help="seuil de lissage de sig(e_dot)^(2-gamma) (0 = article)")
    ap.add_argument("--smooth-s", type=float, default=0.0,
                    help="seuil de lissage de sig(s)^rho (0 = article)")
    ap.add_argument("--out", default="boucle_interne.png")
    a = ap.parse_args()
    global TS
    TS = a.ts
    SMOOTH["de"], SMOOTH["s"] = a.smooth_de, a.smooth_s
    dot_label = "filtree" if (a.noise or a.dot == "filtered") else "exacte"

    scen = [("S1 : sans charge", 1.0, 0.0),
            ("S2 : charge 3 kg (m/mh=1.67)", 1.67, 0.0),
            ("S3 : choc 0.2 s", 1.0, a.shock)]
    fig, ax = plt.subplots(3, 4, figsize=(15, 9), sharex=True)
    for r, (name, mr, sh) in enumerate(scen):
        print(f"\n=== {name} (unc={a.unc}, bruit={a.noise}, derivee {dot_label}, Ts={TS}, lissage de={SMOOTH["de"]} s={SMOOTH["s"]}) ===")
        res = {}
        for kind in ("fntsm", "ntsm"):
            o = run(kind, a.T, mr, sh, a.shock_t0, a.unc, a.noise, a.dot, a.ntsm_sign)
            res[kind] = (o, metrics(o, a.shock_t0 if sh else None))
        keys = list(res["fntsm"][1].keys())
        print(f"{'':20s} {'FNTSM':>12s} {'NTSM':>12s}")
        for k in keys:
            print(f"{k:20s} {res['fntsm'][1][k]:12.4g} {res['ntsm'][1][k]:12.4g}")
        for c, (key, lab) in enumerate([("ev", "erreur v (m/s)"), ("ew", "erreur w (rad/s)"),
                                        ("u1", "u1 (V)"), ("u2", "u2 (V)")]):
            for kind, col in (("fntsm", "C0"), ("ntsm", "C3")):
                o = res[kind][0]
                ax[r, c].plot(o["t"], o[key], col, lw=0.9, label=kind.upper())
            ax[r, c].set_title(f"{name}\n{lab}" if c == 0 else lab, fontsize=9)
            ax[r, c].grid(alpha=0.3)
    ax[0, 0].legend()
    for c in range(4):
        ax[2, c].set_xlabel("t (s)")
    fig.tight_layout()
    fig.savefig(a.out, dpi=105)
    print("\nfigure :", a.out)


if __name__ == "__main__":
    main()
