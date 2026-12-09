#!/usr/bin/env python3
"""make_report_figures.py : two English figures for README.md (control chain, reference trajectories).
Run from the scripts folder:  python3 make_report_figures.py [output folder]   (default: ../../docs/figures)"""
import os, sys, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tracking_core import Circle, Eight

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join("..", "..", "docs", "figures")
os.makedirs(OUT, exist_ok=True)
INK, MUTED, GRID = "#1f2328", "#5b6470", "#d9dde2"
BLUE, ORANGE, GREEN = "#2a74d6", "#e8683a", "#1aa97a"
plt.rcParams.update({"font.family": "DejaVu Sans", "savefig.facecolor": "white", "figure.facecolor": "white"})


def box(ax, x, y, w, h, text, fc="#f4f6f8", ec=INK, fs=9.5, bold=False, lw=1.2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08", fc=fc, ec=ec, lw=lw))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, color=INK, fontweight="bold" if bold else "normal", linespacing=1.35)


def arrow(ax, p, q, color=INK, rad=0.0, lw=1.4, style="-|>", ls="-"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=12, lw=lw, color=color, connectionstyle=f"arc3,rad={rad}", linestyle=ls, shrinkA=0, shrinkB=0))


def label(ax, x, y, text, fs=8.8, color=MUTED, ha="center", va="center", style="normal"):
    ax.text(x, y, text, fontsize=fs, color=color, ha=ha, va=va, fontstyle=style, linespacing=1.3)


def chain():
    fig, ax = plt.subplots(figsize=(14.4, 5.8))
    ax.set_xlim(0, 14.4); ax.set_ylim(0, 5.8); ax.axis("off")
    y0, h = 3.0, 1.1
    box(ax, 0.15, y0, 2.0, h, "Reference\ntrajectory\n$(x_r,y_r,\\varphi_r,v_r,\\omega_r)$", fs=9)
    box(ax, 2.75, y0, 1.9, h, "Pose error in\nrobot frame\n$(x_e,\\,y_e,\\,\\varphi_e)$", fs=9)
    box(ax, 5.25, y0, 1.9, h, "Outer loop\nKanayama\n$(v_d,\\ \\omega_d)$", fc="#e8f0fc", ec=BLUE, bold=True, fs=9.5)
    box(ax, 7.75, y0, 2.3, h, "Inner loop\n$u=u_{eq}+u_r-\\hat d$\nFNTSM and observer", fc="#e6f6ef", ec=GREEN, bold=True, fs=9.5)
    box(ax, 10.65, y0, 1.5, h, "Wheel limit\nand 0.01\nquantizer", fs=9)
    box(ax, 13.1, y0, 1.1, h, "TurtleBot3\nBurger", fc="#fdeee8", ec=ORANGE, bold=True, fs=9)
    ym = y0 + h / 2
    for a_, b_ in ((2.15, 2.75), (4.65, 5.25), (7.15, 7.75), (10.05, 10.65), (12.15, 13.1)):
        arrow(ax, (a_, ym), (b_, ym))
    label(ax, 6.2, 4.4, "kx = 1.7,  ky = 100,  kφ = 15", fs=8.6)
    label(ax, 8.9, 4.4, "k1 = 5,  k2 = 1.0,  ρ = 0.8", fs=8.6)
    label(ax, 11.4, 4.4, "|v| + |ω|·L/2 ≤ 0.20 m/s", fs=8.6)
    label(ax, 12.62, ym + 0.22, "/cmd_vel", fs=8.0, color=INK)
    # disturbance
    box(ax, 12.45, 4.95, 1.7, 0.6, "Disturbance $d$", fc="#fff7e0", ec="#b88a00", fs=9)
    arrow(ax, (13.65, 4.95), (13.65, y0 + h), color="#b88a00")
    ax.text(12.3, 5.25, "software shocks, blower gusts,\nfoot pushes, start offset", fontsize=8.4, color=MUTED, ha="right", va="center", linespacing=1.3)
    # pose feedback
    ybot = 0.95
    arrow(ax, (13.65, y0), (13.65, ybot), color=ORANGE, style="-")
    arrow(ax, (13.65, ybot), (3.7, ybot), color=ORANGE, style="-")
    arrow(ax, (3.7, ybot), (3.7, y0), color=ORANGE)
    label(ax, 11.6, ybot - 0.27, "/odom pose $(x, y, \\varphi)$ and velocity, 20 Hz", fs=9, color=ORANGE)
    # velocity box on the feedback line
    box(ax, 8.6, 1.75, 2.1, 0.75, "3-point mean of the\nmeasured velocity $y$", fs=8.6)
    arrow(ax, (9.65, ybot), (9.65, 1.75), color=ORANGE)
    arrow(ax, (9.4, 2.5), (9.0, y0), color=ORANGE)
    # observer
    box(ax, 5.35, 1.75, 2.5, 0.75, "Disturbance observer\n$\\hat d = Q(s)\\,(y-\\hat y)/K$", fc="#e6f6ef", ec=GREEN, fs=8.8)
    arrow(ax, (8.6, 2.12), (7.85, 2.12), color=ORANGE)
    arrow(ax, (6.9, 2.5), (8.1, y0), color=GREEN)
    label(ax, 6.55, 2.8, "$\\hat d$", fs=11, color=GREEN)
    label(ax, 6.6, 1.45, "the model $P_n$ is driven by the command actually sent", fs=8.2, color=MUTED)
    ax.text(0.15, 5.5, "Control chain, executed at 20 Hz in tracking_node.py", fontsize=12, fontweight="bold", color=INK, va="center")
    ax.text(0.15, 5.12, "The same Python classes run on the robot and in the simulators.", fontsize=9.5, color=MUTED, va="center")
    fig.savefig(os.path.join(OUT, "fig_control_chain.png"), dpi=170, bbox_inches="tight")
    plt.close(fig)


def trajectories():
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.0))
    c = Circle(0, 0, 0, R=0.30, v_ref=0.12)
    n = 400
    pts = [c.ref(15.7 * i / n) for i in range(n + 1)]
    ax = axes[0]
    ax.plot([100 * p[0] for p in pts], [100 * p[1] for p in pts], color=INK, lw=2)
    ax.plot([0], [0], "o", color=ORANGE, ms=8)
    ax.annotate("start, heading +x", (0, 0), (-13, 5), fontsize=9, color=ORANGE)
    ax.set_title("Circle, R = 0.30 m, 0.12 m/s, 15.7 s per lap", fontsize=11, loc="left")
    e = Eight(0, 0, 0, a=0.4, W=0.2)
    pts2 = [e.ref(31.4 * i / n) for i in range(n + 1)]
    ax2 = axes[1]
    ax2.plot([100 * p[0] for p in pts2], [100 * p[1] for p in pts2], color=INK, lw=2)
    ax2.plot([0], [0], "o", color=ORANGE, ms=8)
    ax2.annotate("start, heading +x", (0, 0), (5, 6), fontsize=9, color=ORANGE)
    ax2.set_title("Figure-eight, a = 0.4 m, 31.4 s per pass", fontsize=11, loc="left")
    for a in axes:
        a.set_aspect("equal"); a.grid(True, color=GRID, lw=0.8); a.set_xlabel("x (cm)"); a.set_ylabel("y (cm)")
        for s in ("top", "right"): a.spines[s].set_visible(False)
    fig.suptitle("Reference trajectories, drawn in the robot frame at the start of each run", fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_trajectories.png"), dpi=170, bbox_inches="tight")
    plt.close(fig)


chain(); trajectories(); print("ok", OUT)
