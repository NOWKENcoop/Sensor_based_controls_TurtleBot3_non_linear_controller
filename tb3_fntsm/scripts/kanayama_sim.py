#!/usr/bin/env python3
"""
Phase 2 - Etape 2.1 : boucle externe de Kanayama seule (sans ROS).

Hypothese de l'article : la boucle interne est parfaite, donc v = vd et w = wd.
Le robot est simule par sa cinematique (eq. 1 de l'article), integree par
Runge-Kutta d'ordre 4.

Usage :
    python3 kanayama_sim.py                    # cercle de l'article (R=0.4, wr=1.2)
    python3 kanayama_sim.py --profile tb3      # cercle adapte au TurtleBot3
    python3 kanayama_sim.py --kx 3 --ky 3 --kphi 2
"""
import argparse
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def wrap(a):
    """Ramene un angle dans ]-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def circle_ref(t, R, wr):
    """Trajectoire de reference : cercle de rayon R, vitesse angulaire wr."""
    xr = R * np.cos(wr * t)
    yr = R * np.sin(wr * t)
    phir = wr * t + np.pi / 2          # cap tangent a la trajectoire
    vr = R * wr
    return xr, yr, phir, vr, wr


def kanayama(pose, ref, kx, ky, kphi):
    """Loi de Kanayama (eq. 49-51 de l'article). Retourne vd, wd et l'erreur."""
    x, y, phi = pose
    xr, yr, phir, vr, wr = ref
    dx, dy = xr - x, yr - y
    xe = np.cos(phi) * dx + np.sin(phi) * dy
    ye = -np.sin(phi) * dx + np.cos(phi) * dy
    phie = wrap(phir - phi)
    vd = kx * xe + vr * np.cos(phie)
    wd = wr + vr * (ky * ye + kphi * np.sin(phie))
    return vd, wd, np.array([xe, ye, phie])


def f(pose, v, w):
    """Cinematique du robot unicycle."""
    return np.array([v * np.cos(pose[2]), v * np.sin(pose[2]), w])


def simulate(R, wr, kx, ky, kphi, init_err, T, dt, vmax=None, wmax=None):
    n = int(T / dt) + 1
    t = np.arange(n) * dt
    xr0, yr0, phir0, _, _ = circle_ref(0.0, R, wr)
    # etat initial = reference + erreur (ex, ey dans le repere monde, cap)
    pose = np.array([xr0 + init_err[0], yr0 + init_err[1], phir0 + init_err[2]])
    log = {k: np.zeros(n) for k in
           ["x", "y", "phi", "xr", "yr", "xe", "ye", "phie", "vd", "wd", "V"]}
    for i, ti in enumerate(t):
        ref = circle_ref(ti, R, wr)
        vd, wd, e = kanayama(pose, ref, kx, ky, kphi)
        if vmax is not None:
            vd = float(np.clip(vd, -vmax, vmax))
        if wmax is not None:
            wd = float(np.clip(wd, -wmax, wmax))
        V = 0.5 * (e[0] ** 2 + e[1] ** 2) + (1 - np.cos(e[2])) / ky
        for k, val in zip(log, [pose[0], pose[1], pose[2], ref[0], ref[1],
                                e[0], e[1], e[2], vd, wd, V]):
            log[k][i] = val
        # RK4 sur la cinematique avec (v, w) = (vd, wd) maintenus sur le pas
        k1 = f(pose, vd, wd)
        k2 = f(pose + 0.5 * dt * k1, vd, wd)
        k3 = f(pose + 0.5 * dt * k2, vd, wd)
        k4 = f(pose + dt * k3, vd, wd)
        pose = pose + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return t, log


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--profile", choices=["article", "tb3"], default="article")
    p.add_argument("--kx", type=float, default=1.7)
    p.add_argument("--ky", type=float, default=1.7)
    p.add_argument("--kphi", type=float, default=1.5)
    p.add_argument("--T", type=float, default=None)
    p.add_argument("--dt", type=float, default=0.01)
    p.add_argument("--out", default="kanayama_cercle.png")
    a = p.parse_args()

    if a.profile == "article":
        R, wr = 0.4, 1.2                 # article : vr = 0.48 m/s
        T = a.T or 12.0
        sat = (None, None)
    else:
        R, wr = 0.5, 0.3                 # vr = 0.15 m/s (adapte au TurtleBot3)
        T = a.T or 40.0
        sat = (0.22, 2.84)               # limites a verifier sur la fiche constructeur

    init_err = (0.10, -0.10, np.deg2rad(15))   # erreur initiale (m, m, rad)
    t, L = simulate(R, wr, a.kx, a.ky, a.kphi, init_err, T, a.dt, *sat)

    # --- indicateurs ---
    pos_err = np.hypot(L["xe"], L["ye"])
    dV = np.diff(L["V"])
    print(f"profil={a.profile}  R={R} m  wr={wr} rad/s  vr={R*wr:.3f} m/s")
    print(f"gains : kx={a.kx} ky={a.ky} kphi={a.kphi}   dt={a.dt}")
    print(f"erreur de position initiale : {pos_err[0]:.4f} m")
    for thr in (0.05, 0.01, 0.001):
        idx = np.where(pos_err > thr)[0]
        ts = t[idx[-1] + 1] if len(idx) and idx[-1] + 1 < len(t) else 0.0
        print(f"  temps pour rester sous {thr*1000:5.0f} mm : {ts:6.2f} s")
    print(f"erreur de position finale  : {pos_err[-1]:.2e} m")
    print(f"erreur de cap finale       : {np.rad2deg(abs(L['phie'][-1])):.2e} deg")
    print(f"V decroissante partout ?   : {bool(np.all(dV <= 1e-9))}"
          f"   (max dV = {dV.max():.2e})")
    print(f"vd in [{L['vd'].min():.3f}, {L['vd'].max():.3f}] m/s ; "
          f"wd in [{L['wd'].min():.3f}, {L['wd'].max():.3f}] rad/s")

    # --- figures ---
    fig, ax = plt.subplots(2, 2, figsize=(11, 8))
    ax[0, 0].plot(L["xr"], L["yr"], "k--", label="reference")
    ax[0, 0].plot(L["x"], L["y"], "C0", label="robot")
    ax[0, 0].plot(L["x"][0], L["y"][0], "C3o", label="depart")
    ax[0, 0].set_aspect("equal"); ax[0, 0].legend()
    ax[0, 0].set_xlabel("x (m)"); ax[0, 0].set_ylabel("y (m)")
    ax[0, 0].set_title("Trajectoire")
    ax[0, 1].plot(t, L["xe"], label="xe (m)")
    ax[0, 1].plot(t, L["ye"], label="ye (m)")
    ax[0, 1].plot(t, L["phie"], label="phie (rad)")
    ax[0, 1].axhline(0, color="k", lw=0.5); ax[0, 1].legend()
    ax[0, 1].set_xlabel("t (s)"); ax[0, 1].set_title("Erreurs de posture (repere robot)")
    ax[1, 0].plot(t, L["vd"], label="vd (m/s)")
    ax[1, 0].plot(t, L["wd"], label="wd (rad/s)")
    ax[1, 0].legend(); ax[1, 0].set_xlabel("t (s)")
    ax[1, 0].set_title("Commandes de la boucle externe")
    ax[1, 1].semilogy(t, L["V"] + 1e-18)
    ax[1, 1].set_xlabel("t (s)"); ax[1, 1].set_title("Fonction de Lyapunov V")
    ax[1, 1].grid(True, which="both", alpha=0.3)
    fig.suptitle(f"Kanayama seul - profil {a.profile} (kx={a.kx}, ky={a.ky}, kphi={a.kphi})")
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print("figure :", a.out)


if __name__ == "__main__":
    main()
