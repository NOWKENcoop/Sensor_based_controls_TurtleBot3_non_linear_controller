#!/usr/bin/env python3
"""
make_figures.py - regenere les figures du README (docs/figures/*.png).

Les figures de TRAJECTOIRES et d'APPROCHE sont tracees avec le meme code que le robot (tracking_core.py).
Les figures marquees "simulation" utilisent le simulateur valide (robot_model_sim.py / inner_loop_robot_sim.py).
Les valeurs "reel" des figures de resultats sont celles mesurees sur le robot (a mettre a jour ici au fur
et a mesure : voir le dictionnaire REEL plus bas).

Usage :  python3 make_figures.py                 (ecrit dans ../../docs/figures)
         python3 make_figures.py --out /chemin   (autre dossier)
"""
import argparse
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                   # noqa: E402
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Circle as MCircle  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tracking_core import Circle, Eight, Tracker, CmdQuantizer   # noqa: E402
from robot_model_sim import Axe, DT, TS, L                        # noqa: E402

# --- palette validee (voir skill dataviz) : bleu / orange / aqua, encre et surface neutres -----------------
SURF, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
BLUE, ORANGE, AQUA, VIOLET = "#2a78d6", "#eb6834", "#1baf7a", "#6250d6"

plt.rcParams.update({
    "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF,
    "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "text.color": INK, "font.size": 10, "axes.titlesize": 11, "axes.titleweight": "bold",
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "axes.axisbelow": True, "legend.frameon": False,
})

# Valeurs mesurees SUR LE ROBOT (erreur moyenne loggee, mm) et simulateur (5 tirages, bruit de pose 1 mm).
# (sans boucle interne, avec boucle interne + filtres corr_tau 0.2 / dvd_tau 0.3)
REEL = {
    "nominal": (5.7, 1.8), "biais w": (6.8, 5.0), "choc w": (5.9, 2.3),
    "gain v ×0,8": (14.9, 10.1), "gain w ×0,8": (23.1, 11.4), "huit": (8.1, 2.6),
}
SIM = {
    "nominal": (6.1, 1.7), "biais w": (7.2, 4.4), "choc w": (6.4, 2.3),
    "gain v ×0,8": (14.5, 9.9), "gain w ×0,8": (24.5, 11.8), "huit": (8.5, 2.5),
}
XLAB = {"nominal": "nominal", "biais w": "biais w\n+0,06 rad/s *", "choc w": "choc w\n0,3 rad/s, 0,6 s",
        "gain v ×0,8": "gain linéaire\n×0,8", "gain w ×0,8": "gain angulaire\n×0,8", "huit": "huit\n(nominal)"}


def save(fig, out, name):
    p = os.path.join(out, name)
    fig.savefig(p, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print("ecrit", p)


# ---------------------------------------------------------------------------------------------------------
def fig_trajectoires(out):
    cases = [
        ("Cercle  R = 0,30 m, v = 0,12 m/s", Circle(0, 0, 0, 0.3, 0.12), 2 * math.pi * 0.3 / 0.12,
         "T = 15,7 s par tour (essai principal : 3 tours = 47,1 s)"),
        ("Cercle  R = 0,20 m, v = 0,10 m/s", Circle(0, 0, 0, 0.2, 0.10), 2 * math.pi * 0.2 / 0.10,
         "T = 12,6 s par tour"),
        ("Huit (Gerono)  a = 0,4 m, W = 0,2 rad/s", Eight(0, 0, 0, 0.4, 0.2), 2 * math.pi / 0.2,
         "T = 31,4 s par huit (35 s de suivi en essai)"),
    ]
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.6))
    for ax, (title, tr, T, note) in zip(axs, cases):
        n = 400
        pts = [tr.ref(T * i / n) for i in range(n + 1)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        ax.plot(xs, ys, color=BLUE, lw=2.0, solid_capstyle="round")
        for k in (0.2, 0.45, 0.7, 0.95):                      # fleches de sens de parcours
            i = int(k * n)
            ax.annotate("", xy=(xs[i + 1], ys[i + 1]), xytext=(xs[i], ys[i]),
                        arrowprops=dict(arrowstyle="-|>", color=BLUE, lw=1.6, mutation_scale=14))
        # pose de depart : cap = axe x
        ax.plot([0], [0], "o", color=SURF, mec=INK, mew=1.6, ms=9, zorder=5)
        ax.annotate("", xy=(0.11, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color=INK, lw=2.0,
                                                                     mutation_scale=16), zorder=6)
        ax.text(0.0, -0.045, "départ (cap →)", ha="center", va="top", color=INK, fontsize=9)
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=INK2, lw=1.0, ls=(0, (4, 3))))
        ax.text((x0 + x1) / 2, y1 + 0.03, f"emprise {x1 - x0:.2f} × {y1 - y0:.2f} m".replace(".", ","),
                ha="center", color=INK2, fontsize=9)
        ax.set_aspect("equal")
        ax.set_xlim(x0 - 0.18, x1 + 0.18)
        ax.set_ylim(y0 - 0.14, y1 + 0.13)
        ax.set_title(title + "\n" + note.replace("\n", " · "), fontsize=10)
        ax.set_xlabel("x (m), repère du robot au départ")
    axs[0].set_ylabel("y (m)")
    fig.suptitle("Trajectoires de référence (tracées dans le repère du robot au départ ; "
                 "le robot est posé sur le départ, anchor:=robot)", fontsize=10.5, color=INK2, y=1.0)
    fig.tight_layout()
    save(fig, out, "fig_trajectoires.png")


# ---------------------------------------------------------------------------------------------------------
def fig_architecture(out):
    fig, ax = plt.subplots(figsize=(13, 4.8))
    ax.set_xlim(0, 13)
    ax.set_ylim(0, 4.8)
    ax.axis("off")
    ax.grid(False)

    def box(x, y, w, h, title, sub="", fc="#ffffff", ec=INK2, tc=INK, lw=1.2, ls="-"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12",
                                    fc=fc, ec=ec, lw=lw, ls=ls))
        ax.text(x + w / 2, y + h * (0.66 if sub else 0.5), title, ha="center", va="center", fontsize=10,
                fontweight="bold", color=tc)
        if sub:
            ax.text(x + w / 2, y + h * 0.30, sub, ha="center", va="center", fontsize=8.2, color=INK2,
                    linespacing=1.25)

    def arrow(p, q, color=INK2, lw=1.4, rad=0.0, ls="-"):
        ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=13, color=color, lw=lw,
                                     connectionstyle=f"arc3,rad={rad}", ls=ls))

    y, h, w = 2.9, 1.25, 1.75
    xs = [0.2, 2.35, 4.5, 6.65, 8.8, 10.95]
    box(xs[0], y, w, h, "Référence", "cercle / huit\n(xr, yr, φr, vr, wr)")
    box(xs[1], y, w, h, "Kanayama", "kx 1,7 · ky 30 · kφ 6\n→ vd, wd")
    box(xs[2], y, w, h, "Boucle interne", "FNTSM + observateur\n(inner_loop:=…)", ec=BLUE, lw=2.0)
    box(xs[3], y, w, h, "Perturbation", "essais seulement\n(pert_*)", ls=(0, (4, 3)))
    box(xs[4], y, w, h, "Saturation", "roue ≤ 0,20 m/s\n(courbure conservée)")
    box(xs[5], y, w, h, "Quantification", "au centième\nquant_mode:=sd")
    for i in range(5):
        arrow((xs[i] + w + 0.02, y + h / 2), (xs[i + 1] - 0.02, y + h / 2))
    # robot
    box(10.95, 0.55, w, 1.15, "TurtleBot3", "Burger · /cmd_vel →\nretard ≈ 0,15 s", fc="#f1f0ec")
    arrow((xs[5] + w / 2, y - 0.02), (xs[5] + w / 2, 0.55 + 1.15 + 0.02))
    ax.text(xs[5] + w / 2 + 0.1, 2.28, "/cmd_vel\n(v, w)", fontsize=8.5, color=INK2, va="center")
    # retours
    box(6.65, 0.55, w + 1.0, 1.15, "/odom", "pose (x, y, φ) et vitesse\nvitesse : moyenne glissante ×3", fc="#f1f0ec")
    arrow((10.95 - 0.02, 0.55 + 1.15 / 2), (6.65 + w + 1.0 + 0.02, 0.55 + 1.15 / 2))
    arrow((6.65 + 0.4, 0.55 + 1.15 + 0.02), (4.5 + w * 0.6, y - 0.02), color=BLUE, lw=1.6, rad=0.0)
    ax.text(6.35, 2.33, "vitesse mesurée\n(v_meas, w_meas)", fontsize=8.5, color=BLUE, ha="left", va="center")
    arrow((6.65 + 0.2, 0.55 + 1.15 / 2 + 0.2), (xs[1] + w * 0.5, y - 0.02), rad=0.0)
    ax.text(3.0, 2.15, "pose mesurée\n(erreur de suivi)", fontsize=8.5, color=INK2, ha="center", va="center")
    ax.text(0.2, 0.5, "Boucle externe (Kanayama) : cinématique, corrige la position.\n"
                      "Boucle interne (FNTSM adaptée) : corrige l'écart de vitesse v, w → robuste aux perturbations.",
            fontsize=9, color=INK2, va="top")
    ax.set_title("Chaîne de commande (identique dans le nœud ROS tracking_node.py et dans le simulateur)", loc="left")
    save(fig, out, "fig_architecture.png")


# ---------------------------------------------------------------------------------------------------------
def fig_approche(out):
    traj = Circle(0, 0, 0, 0.3, 0.12)
    tr = Tracker(traj, mode="hybrid", kx=1.7, ky=30.0, kphi=6.0, v_roue_max=0.20)
    ax_v, ax_w = Axe(0.997, 0.11, 0.06), Axe(0.947, 0.04, 0.09)
    pose = [-0.55, -0.45, math.radians(130)]
    P = [(tuple(pose), "ALIGN")]
    for _ in range(int(60 / TS)):
        v, w, info = tr.step(tuple(pose), TS)
        for _ in range(round(TS / DT)):
            vv, ww = ax_v.step(v), ax_w.step(w)
            pose[0] += vv * math.cos(pose[2]) * DT
            pose[1] += vv * math.sin(pose[2]) * DT
            pose[2] += ww * DT
        P.append((tuple(pose), info["state"]))
        if tr.state == "TRACK" and tr.s > 12:
            break
    fig, ax = plt.subplots(figsize=(7.2, 6.2))
    ref = [traj.ref(15.7 * i / 200) for i in range(201)]
    ax.plot([p[0] for p in ref], [p[1] for p in ref], color=INK2, lw=1.2, ls=(0, (4, 3)))
    ax.text(0.36, 0.58, "cercle de référence\n(pointillés)", color=INK2, fontsize=9)
    for st, col in (("DRIVE", ORANGE), ("TRACK", BLUE)):
        seg = [(p[0][0], p[0][1]) for p in P if p[1] == st]
        if seg:
            ax.plot([s[0] for s in seg], [s[1] for s in seg], color=col, lw=2.2, solid_capstyle="round")
    def robot(p, col, lab, dx, dy, ha="left"):
        ax.plot([p[0]], [p[1]], "o", color=SURF, mec=col, mew=2, ms=9, zorder=5)
        ax.annotate("", xy=(p[0] + 0.1 * math.cos(p[2]), p[1] + 0.1 * math.sin(p[2])), xytext=(p[0], p[1]),
                    arrowprops=dict(arrowstyle="-|>", color=col, lw=2.0, mutation_scale=14), zorder=6)
        ax.text(p[0] + dx, p[1] + dy, lab, fontsize=9, color=INK, ha=ha, va="center")
    first = P[0][0]
    last_drive = [p for p in P if p[1] == "DRIVE"][-1][0]
    robot(first, INK2, "① ALIGN : tourne sur place\n   vers le point de départ", 0.07, -0.02)
    robot(last_drive, INK2, "", 0, 0)
    ax.text(-0.78, -0.16, "② DRIVE : avance vers\n    le départ (orange)", fontsize=9, ha="left", va="center")
    ax.plot([0], [0], "o", color=SURF, mec=INK, mew=1.8, ms=10, zorder=7)
    ax.annotate("", xy=(0.1, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color=INK, lw=2.2,
                                                                 mutation_scale=15), zorder=8)
    ax.text(-0.02, 0.07, "③ TURN : tourne sur place\n    jusqu'au cap φ0", fontsize=9, ha="right", va="center")
    ax.text(0.33, -0.14, "④ TRACK : Kanayama (bleu)", fontsize=9, color=BLUE, ha="left")
    ax.set_aspect("equal")
    ax.set_xlim(-0.8, 0.75)
    ax.set_ylim(-0.7, 0.75)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Mode hybride : du point de départ éloigné à la trajectoire\n"
                 "(simulation du robot réel identifié)", loc="left")
    save(fig, out, "fig_approche_hybride.png")


# ---------------------------------------------------------------------------------------------------------
def fig_plafond(out):
    e = Eight(0, 0, 0, 0.4, 0.2)
    peak8 = max(r[3] + abs(r[4]) * L / 2 for r in (e.ref(31.4 * i / 600) for i in range(601)))
    rows = [  # nom, demande roue exterieure de la reference, erreur moyenne mesuree (mm)
        ("Cercle R = 0,3 m · v = 0,12", 0.12 + 0.12 / 0.3 * L / 2, "7 mm (5 mm avec quant_mode sd)"),
        ("Cercle R = 0,2 m · v = 0,10", 0.10 + 0.10 / 0.2 * L / 2, "9 mm"),
        ("Huit a = 0,4 m · W = 0,2", peak8, "8 mm"),
        ("Cercle R = 0,3 m · v = 0,15", 0.15 + 0.15 / 0.3 * L / 2, "66 mm : réserve < 0,01 m/s, la correction sature"),
    ]
    fig, ax = plt.subplots(figsize=(9.2, 3.9))
    ys = list(range(len(rows)))[::-1]
    for y, (name, d, txt) in zip(ys, rows):
        col = ORANGE if d > 0.18 else BLUE
        ax.barh(y, d, height=0.5, color=col, edgecolor=SURF)
        ax.text(0.003, y, f"{d:.3f}".replace(".", ","), va="center", color="#ffffff", fontsize=9, fontweight="bold")
        ax.text(0.2025, y, txt, va="center", color=INK, fontsize=9)
    ax.set_yticks(ys)
    ax.set_yticklabels([r[0] for r in rows])
    ax.axvline(0.16, color=INK2, lw=1.2, ls=(0, (4, 3)))
    ax.text(0.16, len(rows) - 0.42, "marge conseillée 0,16", ha="right", fontsize=8.5, color=INK2)
    ax.axvline(0.197, color=INK, lw=1.6)
    ax.text(0.197, len(rows) - 0.42, "plafond mesuré 0,197 ", ha="left", fontsize=8.5, color=INK)
    ax.set_xlim(0, 0.38)
    ax.set_ylim(-0.6, len(rows) - 0.2)
    ax.set_xlabel("demande maximale sur la roue extérieure, |v_ref| + |w_ref|·L/2   (m/s, L = 0,160 m)")
    ax.grid(axis="y", visible=False)
    ax.set_title("Règle de choix des vitesses : rester sous la marge, la correction a besoin de réserve", loc="left")
    save(fig, out, "fig_plafond_roue.png")


# ---------------------------------------------------------------------------------------------------------
def fig_protocole_sol(out):
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.3), gridspec_kw={"width_ratios": [1, 1.25, 1.1]})
    # (a) repérage : vue de dessus
    a = axs[0]
    a.axis("off"); a.grid(False)
    a.set_xlim(-0.15, 0.15); a.set_ylim(-0.17, 0.2); a.set_aspect("equal")
    a.add_patch(FancyBboxPatch((-0.069, -0.07), 0.138, 0.178, boxstyle="round,pad=0.0,rounding_size=0.02",
                               fc="#f1f0ec", ec=INK2, lw=1.4))
    for sx in (-1, 1):
        a.add_patch(Rectangle((sx * 0.08 - 0.009 + (0.009 if sx > 0 else -0.009) * 0, -0.025), 0.018, 0.066,
                              fc=INK2, ec=INK2))
        a.plot([sx * 0.08 - 0.03, sx * 0.08 + 0.03], [0.047, 0.047], color=BLUE, lw=3.2)
    a.annotate("", xy=(0, 0.17), xytext=(0, 0.04), arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.8))
    a.text(0.012, 0.15, "avance", fontsize=9)
    a.text(0, 0.19, "(a) Repérage (vue de dessus)", ha="center", fontsize=10, fontweight="bold")
    a.text(0, -0.1, "scotch (bleu) collé contre l'AVANT\nde chaque roue, perpendiculaire\nà la direction d'avance", ha="center",
           va="top", fontsize=9, color=INK)
    # (b) distance
    b = axs[1]
    b.axis("off"); b.grid(False)
    b.set_xlim(-0.1, 0.75); b.set_ylim(-0.32, 0.32); b.set_aspect("equal")
    for x, al in ((0.0, 0.35), (0.593, 1.0)):
        b.add_patch(FancyBboxPatch((x - 0.069 + 0.07, -0.08), 0.138, 0.16, boxstyle="round,pad=0,rounding_size=0.02",
                                   fc="#f1f0ec", ec=INK2, lw=1.4, alpha=al))
    b.plot([0.07 + 0.07, 0.07 + 0.07], [-0.12, 0.12], color=BLUE, lw=3)
    b.annotate("", xy=(0.593 + 0.14, -0.16), xytext=(0.14, -0.16),
               arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=1.6))
    b.text(0.14 + 0.593 / 2, -0.2, "ruban : 0,596 m   (odométrie 0,593 m)", ha="center", fontsize=9.5, va="top")
    b.text(0.37, 0.27, "(b) Essai de distance", ha="center", fontsize=10, fontweight="bold")
    b.text(0.37, 0.19, "rapport réel / odométrie = 1,005", ha="center", fontsize=9, color=INK2)
    # (c) 3 tours
    c = axs[2]
    c.axis("off"); c.grid(False)
    c.set_xlim(-0.45, 0.45); c.set_ylim(-0.1, 0.95); c.set_aspect("equal")
    t = [i * 2 * math.pi / 200 for i in range(201)]
    c.plot([0.3 * math.sin(a_) for a_ in t], [0.3 - 0.3 * math.cos(a_) for a_ in t], color=BLUE, lw=2)
    c.plot([0], [0], "o", color=SURF, mec=INK, mew=1.8, ms=9, zorder=5)
    c.text(0, -0.05, "scotch de départ", ha="center", va="top", fontsize=9)
    c.text(0, 0.35, "3 tours\n47,1 s", ha="center", va="center", fontsize=10, color=BLUE)
    c.text(0, 0.93, "(c) Fermeture après 3 tours", ha="center", fontsize=10, fontweight="bold")
    c.text(0.0, 0.84, "écart d'arrivée : sol ≈ 22 mm / odométrie 23,9 mm", ha="center", fontsize=9, color=INK2)
    c.text(0.0, 0.78, "(trop petit pour être dessiné à l'échelle)", ha="center", fontsize=8.2, color=INK2)
    fig.suptitle("Validation de l'odométrie au sol : repérage et deux essais", fontsize=11, fontweight="bold", y=1.02)
    save(fig, out, "fig_protocole_sol.png")


# ---------------------------------------------------------------------------------------------------------
def fig_resultats(out):
    names = list(REEL)
    fig, ax = plt.subplots(figsize=(12, 4.8))
    w = 0.19
    for i, n in enumerate(names):
        for j, (lab, col) in enumerate((("sans", ORANGE), ("avec", BLUE))):
            xs_ = i + (j - 0.5) * 2 * w
            ax.bar(xs_ - w / 2 - 0.005, REEL[n][j], w, color=col, edgecolor=SURF, lw=2)
            ax.bar(xs_ + w / 2 + 0.005, SIM[n][j], w, color=SURF, edgecolor=col, lw=1.6, hatch="////")
            ax.text(xs_ - w / 2 - 0.005, REEL[n][j] + 0.5, f"{REEL[n][j]:.1f}".replace(".", ","), ha="center",
                    fontsize=8.6, color=INK)
            ax.text(xs_ + w / 2 + 0.005, SIM[n][j] + 0.5, f"{SIM[n][j]:.1f}".replace(".", ","), ha="center",
                    fontsize=8.6, color=INK2)
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels([XLAB[n] for n in names])
    ax.set_ylabel("erreur de position moyenne loggée (mm)")
    ax.grid(axis="x", visible=False)
    ax.set_ylim(0, 29)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(fc=ORANGE, label="sans boucle interne"),
                       Patch(fc=BLUE, label="avec boucle interne FNTSM + filtres"),
                       Patch(fc=SURF, ec=INK2, hatch="////", label="hachuré = simulation ; plein = robot réel")],
              loc="upper left", fontsize=9)
    ax.set_title("Boucle interne : erreur moyenne réelle et simulée dans six situations", loc="left")
    ax.text(0.0, -0.2, "* biais w : la mesure réelle « avec » a été faite sans les filtres (essai à refaire avec "
                       "corr_tau 0,2 et dvd_tau 0,3).", transform=ax.transAxes, fontsize=8.5, color=INK2)
    save(fig, out, "fig_resultats_boucle_interne.png")


# ---------------------------------------------------------------------------------------------------------
def fig_simu_gainw(out):
    import argparse as ap_
    import inner_loop_robot_sim as S
    p = ap_.Namespace(k1=5.0, k2=1.0, k1v=5.0, k2v=1.0, cmax_v=0.06, cmax_w=0.30, noise=0.05, meas_eq=False,
                      pose_noise=1.0)
    pk = dict(t0=10.0, t1=1e9, w_gain=0.8)
    fig, ax = plt.subplots(figsize=(9.4, 4.0))
    for inner, col, lab in ((False, ORANGE, "sans boucle interne"), (True, BLUE, "avec boucle interne FNTSM")):
        T, E, ET, WC, VC = S.simulate(lambda: Circle(0, 0, 0, 0.3, 0.12), 40, inner, pk, p, seed=2)
        ax.plot(T, [1000 * e for e in E], color=col, lw=1.4, label=lab)
        ax.text(T[-1] + 0.3, 1000 * sum(E[-40:]) / 40, lab, color=INK, fontsize=9, va="center")
    ax.axvline(10, color=INK2, lw=1.2, ls=(0, (4, 3)))
    ax.text(10.3, 40.5, "t = 10 s : gain angulaire ×0,8", fontsize=9, color=INK2, va="top")
    ax.set_xlim(0, 52)
    ax.set_ylim(0, 42)
    ax.set_xlabel("temps de suivi (s)")
    ax.set_ylabel("erreur de position loggée (mm)")
    ax.set_title("Simulation : actionneur angulaire dégradé (cercle R = 0,3 m, v = 0,12 m/s)", loc="left")
    save(fig, out, "fig_simu_gain_w.png")


def _sim_ns(**kw):
    import argparse as ap_
    d = dict(k1=5.0, k2=1.0, k1v=5.0, k2v=1.0, cmax_v=0.06, cmax_w=0.30, noise=0.05, meas_eq=False,
             pose_noise=1.0, corr_tau=0.2, dvd_tau=0.3, dob_tau=0.3, dob_hold=0.5, plant_k=1.0, plant_td=0.0)
    d.update(kw)
    return ap_.Namespace(**d)


VARIANT_COL = {"none": ORANGE, "ff": "#52514e", "fntsm": BLUE, "dob": VIOLET, "fntsm_dob": AQUA}
VARIANT_LAB = {"none": "sans boucle interne", "ff": "inversion seule", "fntsm": "FNTSM (article adapté)",
               "dob": "observateur seul", "fntsm_dob": "FNTSM + observateur"}


def fig_observateur_sim(out):
    """SIMULATION : ce que fait l'observateur de perturbation (extension du projet, absente de l'article)."""
    import inner_loop_robot_sim as S
    p = _sim_ns()
    traj = lambda: Circle(0, 0, 0, 0.3, 0.12)
    fig, axs = plt.subplots(1, 3, figsize=(14.2, 4.0), gridspec_kw=dict(width_ratios=[1.25, 1, 1]))
    ax = axs[0]
    pk = dict(t0=10.0, t1=1e9, w_gain=0.8)
    for v in ("none", "fntsm", "fntsm_dob"):
        T, E, ET, WC, VC = S.simulate(traj, 40, v, pk, p, seed=2)
        ax.plot(T, [1000 * e for e in ET], color=VARIANT_COL[v], lw=1.5)
        ax.text(T[-1] + 0.4, 1000 * sum(ET[-40:]) / 40, VARIANT_LAB[v], color=INK, fontsize=8.6, va="center")
    ax.axvline(10, color=INK2, lw=1.1, ls=(0, (4, 3)))
    ax.text(10.4, 38.5, "gain angulaire ×0,8", fontsize=8.6, color=INK2, va="top")
    ax.set_xlim(0, 58); ax.set_ylim(0, 40)
    ax.set_xlabel("temps de suivi (s)"); ax.set_ylabel("erreur de position réelle (mm)")
    ax.set_title("Gain angulaire dégradé", loc="left")
    for ax, pk, t_end, ttl, lab in ((axs[1], dict(t0=10.0, t1=25.0, w_bias=0.06), 40, "Biais de +0,06 rad/s sur w", 0.06),
                                    (axs[2], dict(t0=15.0, t1=15.6, w_bias=0.30), 25, "Choc de 0,3 rad/s pendant 0,6 s", 0.30)):
        tr = {}
        S.simulate(traj, t_end, "dob", pk, p, seed=2, trace=tr)
        t = tr["t"]
        true = [pk["w_bias"] if pk["t0"] <= x < pk["t1"] else 0.0 for x in t]
        ax.plot(t, true, color=INK2, lw=1.3, ls=(0, (4, 3)))
        ax.plot(t, tr["dh_w"], color=AQUA, lw=1.8)
        xl = pk["t0"] + 0.5 if lab < 0.1 else pk["t1"] + 1.5
        ax.text(xl, lab * (0.42 if lab < 0.1 else 0.62), "perturbation estimée", color=AQUA, fontsize=8.8, ha="left")
        if lab < 0.1:
            ax.text(pk["t1"] + 1.0, lab * 0.85, "perturbation injectée", color=INK2, fontsize=8.8, ha="left")
        else:
            ax.text(xl, lab * 1.12, "perturbation injectée", color=INK2, fontsize=8.8, ha="left")
        ax.set_xlim(0, t_end); ax.set_ylim(-0.05 * lab, 1.32 * lab)
        ax.set_xlabel("temps de suivi (s)"); ax.set_ylabel("perturbation équivalente sur w (rad/s)")
        ax.set_title(ttl, loc="left")
    fig.suptitle("Simulation : l'observateur de perturbation estime et annule un biais durable, pas un choc plus court que lui",
                 fontsize=11, fontweight="bold", y=1.03, x=0.01, ha="left")
    fig.tight_layout()
    save(fig, out, "fig_observateur_sim.png")


def fig_variantes_sim(out):
    """SIMULATION : erreur de position RELLE par cas et par variante de boucle interne."""
    import inner_loop_robot_sim as S
    p = _sim_ns()
    traj = lambda: Circle(0, 0, 0, 0.3, 0.12)
    cases = [("nominal", "nominal"), ("biais_w", "biais w\n+0,06 rad/s"), ("choc_w", "choc w\n0,6 s"),
             ("gain_v", "gain linéaire\n×0,8"), ("gain_w", "gain angulaire\n×0,8")]
    variants = ["none", "ff", "fntsm", "dob", "fntsm_dob"]
    fig, ax = plt.subplots(figsize=(11.6, 4.3))
    bw = 0.16
    for j, v in enumerate(variants):
        for i, (cn, _) in enumerate(cases):
            vals = []
            for sd in (1, 2, 3):
                T, E, ET, WC, VC = S.simulate(traj, 40, v, S.SCEN[cn], p, seed=sd)
                vals.append(1000 * sum(ET) / len(ET))
            m = sum(vals) / len(vals)
            x = i + (j - 2) * (bw + 0.01)
            ax.bar(x, m, bw, color=VARIANT_COL[v], edgecolor=SURF, lw=1.5, label=VARIANT_LAB[v] if i == 0 else None)
            ax.text(x, m + 0.5, f"{m:.1f}".replace(".", ","), ha="center", fontsize=7.6, color=INK2)
    ax.set_xticks(range(len(cases)))
    ax.set_xticklabels([c[1] for c in cases])
    ax.set_ylabel("erreur de position réelle moyenne (mm)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left", fontsize=8.6, ncol=1)
    ax.set_title("Simulation : ce que chaque brique apporte (cercle R = 0,3 m, 40 s, 3 tirages de bruit)", loc="left")
    save(fig, out, "fig_variantes_sim.png")


def fig_agitation(out):
    """Agitation de la commande (variation moyenne d'un pas au suivant) mesuree sur le robot."""
    RUG = {  # scenario : {axe : (sans, avec, avec + filtres)}
        "nominal": {"w": (0.0029, 0.0153, 0.0078), "v": (0.0021, 0.0043, 0.0039)},
        "gain angulaire ×0,8": {"w": (0.0035, 0.0270, 0.0059), "v": (0.0027, 0.0146, 0.0029)},
    }
    cols = (ORANGE, BLUE, AQUA)
    labs = ("sans boucle interne", "avec boucle interne", "avec boucle interne + filtres (0,2 s ; 0,3 s)")
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
    for ax, axe, unit in ((axs[0], "w", "rad/s"), (axs[1], "v", "m/s")):
        for i, sc in enumerate(RUG):
            for j in range(3):
                x = i + (j - 1) * 0.26
                val = RUG[sc][axe][j]
                ax.bar(x, val, 0.24, color=cols[j], edgecolor=SURF, lw=1.5)
                ax.text(x, val + (0.0004 if axe == "w" else 0.0002), f"{val:.4f}".replace(".", ","), ha="center",
                        fontsize=8.6, color=INK)
        ax.set_xticks(range(len(RUG)))
        ax.set_xticklabels(list(RUG))
        ax.grid(axis="x", visible=False)
        ax.set_ylabel(f"variation moyenne par pas ({unit})")
        ax.set_title("Vitesse angulaire w" if axe == "w" else "Vitesse linéaire v", loc="left")
    from matplotlib.patches import Patch
    axs[0].legend(handles=[Patch(fc=c, label=l) for c, l in zip(cols, labs)], loc="upper left", fontsize=8.6)
    fig.suptitle("Agitation de la commande envoyée au robot (robot réel, un essai par barre)", fontsize=11,
                 fontweight="bold", y=1.02)
    fig.tight_layout()
    save(fig, out, "fig_agitation.png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "docs",
                                                  "figures"))
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    fig_trajectoires(out)
    fig_architecture(out)
    fig_approche(out)
    fig_plafond(out)
    fig_protocole_sol(out)
    fig_resultats(out)
    fig_simu_gainw(out)
    fig_agitation(out)
    fig_observateur_sim(out)
    fig_variantes_sim(out)


if __name__ == "__main__":
    main()
