#!/usr/bin/env python3
"""
Simulation hors-ROS du comportement a l'engagement sur la trajectoire.
Plante : unicycle, vitesses commandees filtrees (1er ordre, tau=0.1 s - HYPOTHESE),
saturation 0.22 m/s et 2.84 rad/s (a verifier sur la fiche du robot), commande a 50 Hz.

    python3 engage_sim.py                 # compare les 3 modes sur 5 scenarios
    python3 engage_sim.py --traj eight
"""
import argparse, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from tracking_core import Circle, Eight, Tracker, wrap

DT, TAU = 0.02, 0.1

# (nom, x0, y0, phi0_deg) : pose de DEPART DE LA TRAJECTOIRE ; le robot est en (0,0,0)
SCEN = [("S1 devant (30 cm)", 0.3, 0.0, 90),
        ("S2 derriere (30 cm)", -0.3, 0.0, 90),
        ("S3 sur le cote (30 cm)", 0.0, 0.3, 0),
        ("S4 cap oppose", 0.3, 0.0, 180),
        ("S5 loin (1,4 m)", 1.0, 1.0, 135)]


def simulate(traj, mode, T, pose0=(0.0, 0.0, 0.0)):
    tr = Tracker(traj, mode=mode)
    x, y, phi = pose0
    v = w = 0.0
    k = int(round(T / DT))
    L = {n: np.zeros(k) for n in ["t", "x", "y", "phi", "xr", "yr", "v", "w", "err"]}
    states = []
    for i in range(k):
        vc, wc, info = tr.step((x, y, phi), DT)
        # plante : vitesses filtrees, integration RK2
        a = math.exp(-DT / TAU)
        v, w = a * v + (1 - a) * vc, a * w + (1 - a) * wc
        xm, ym, pm = x + 0.5 * DT * v * math.cos(phi), y + 0.5 * DT * v * math.sin(phi), phi + 0.5 * DT * w
        x, y, phi = x + DT * v * math.cos(pm), y + DT * v * math.sin(pm), wrap(phi + DT * w)
        xr = info.get("xr", x); yr = info.get("yr", y)
        for key, val in zip(L, [i * DT, x, y, phi, xr, yr, v, w, math.hypot(xr - x, yr - y)]):
            L[key][i] = val
        states.append(info["state"])
    return tr, L, states


def metrics(tr, L, states):
    t, err = L["t"], L["err"]
    track = np.array([s == "TRACK" for s in states])
    # temps pour entrer (et rester) a moins de 3 cm de la reference
    bad = np.where(err > 0.03)[0]
    t_ok = t[bad[-1] + 1] if len(bad) and bad[-1] + 1 < len(t) else (0.0 if not len(bad) else float("nan"))
    # reaccroissement de l'erreur apres la 1ere fois a moins de 5 cm
    near = np.where(err < 0.05)[0]
    regrow = float(err[near[0]:].max()) if len(near) else float("nan")
    regrow = 0.0 if regrow <= 0.0505 else regrow     # 0 = l'erreur ne repart pas a la hausse
    kk = len(t) if np.isnan(t_ok) else int(round(t_ok / DT))
    path = float(np.sum(np.hypot(np.diff(L["x"][:kk]), np.diff(L["y"][:kk]))))
    return dict(t_3cm=t_ok, regrow=regrow, vmin=float(L["v"].min()), path=path,
                t_eng=tr.t_engage if tr.t_engage is not None else float("nan"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traj", choices=["circle", "eight"], default="circle")
    ap.add_argument("--T", type=float, default=45.0)
    ap.add_argument("--out", default="engagement.png")
    a = ap.parse_args()
    modes = ["article", "hybrid"]
    fig, ax = plt.subplots(len(SCEN), 2, figsize=(9, 3.6 * len(SCEN)))
    print(f"{'scenario':26s} {'mode':8s} {'t<3cm':>7s} {'t engage':>9s} {'reaccr.':>8s} {'v min':>7s} {'trajet(m)':>9s}")
    for r, (name, x0, y0, ph) in enumerate(SCEN):
        for c, mode in enumerate(modes):
            traj = (Circle(x0, y0, math.radians(ph)) if a.traj == "circle"
                    else Eight(x0, y0, math.radians(ph)))
            tr, L, st = simulate(traj, mode, a.T)
            m = metrics(tr, L, st)
            print(f"{name:26s} {mode:8s} {m['t_3cm']:7.2f} {m['t_eng']:9.2f} {m['regrow']:8.3f} {m['vmin']:7.3f} {m['path']:9.2f}")
            A = ax[r, c]
            ts = np.linspace(0, 2 * math.pi / abs(getattr(traj, 'w0', 0.2)) if a.traj == 'circle' else 31.4, 400)
            ref = np.array([traj.ref(s)[:2] for s in ts])
            A.plot(ref[:, 0], ref[:, 1], "k--", lw=0.8)
            A.plot(L["x"], L["y"], "C0", lw=1.2)
            A.plot(0, 0, "C3o"); A.plot(x0, y0, "g^")
            A.set_aspect("equal"); A.grid(alpha=0.3)
            A.set_title(f"{name} - {mode}\nt<3cm={m['t_3cm']:.1f}s  reaccr.={m['regrow']:.2f}m trajet={m['path']:.1f}m  vmin={m['vmin']:.2f}", fontsize=8)
    fig.tight_layout(); fig.savefig(a.out, dpi=80); print("figure :", a.out)


if __name__ == "__main__":
    main()
