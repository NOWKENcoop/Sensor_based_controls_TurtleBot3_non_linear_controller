#!/usr/bin/env python3
"""
robot_model_sim.py - simulation du TurtleBot3 Burger REEL identifie (essais d'echelon),
pilote par le MEME code que le robot (tracking_core.Tracker : Kanayama + approche).

Modele par axe (identifie le 13/11 sur CO-ROBOT09, 3 essais) :
        v(t) = K * u(t - td) filtre par 1/(tau s + 1)
    lineaire : K = 0.94 EN COURBE (0.998 en ligne droite, voir ci-dessous), td = 0.11 s, tau = 0.06 s
    (td + tau ~ 165 ms)
    angulaire: K = 0.949, td = 0.04 s, tau = 0.09 s   (td + tau ~ 130 ms)
NOTE : l'echelon en ligne droite donne K_lin = 0.998, mais les 4 essais en courbe ne sont
reproduits (surtout le cap) qu'avec K_lin = 0.94. Le gain lineaire depend donc de la rotation ;
valeur par defaut = 0.94 (a confirmer par un echelon combine v=0.12, w=0.43).
Plafond de vitesse par roue (mesure : ~0.197 m/s) : chaque roue est ecretee.
L'odometrie est supposee exacte (les erreurs reelles sont mesurees dans le repere odom).

Usage :
    python3 robot_model_sim.py                  # 4 essais de reference : simulation vs reel
    python3 robot_model_sim.py --roue-max 0     # sans plafond de roue
    python3 robot_model_sim.py --klin 0.94      # tester un autre gain lineaire
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tracking_core import Circle, Eight, Tracker  # noqa: E402

DT = 0.005          # pas de la plante (s)
TS = 0.05           # periode de commande (20 Hz)
L = 0.160           # ecartement des roues (m)


class Axe:
    """Retard pur td puis premier ordre de gain K et constante tau."""
    def __init__(self, K, td, tau):
        self.K, self.tau = K, tau
        self.buf = [0.0] * max(1, round(td / DT))
        self.y = 0.0

    def step(self, u):
        self.buf.append(u)
        ud = self.buf.pop(0)
        self.y += DT / self.tau * (self.K * ud - self.y)
        return self.y


def simulate(traj, duration, a):
    ax_v = Axe(a.klin, a.tdlin, a.taulin)
    ax_w = Axe(a.kang, a.tdang, a.tauang)
    pose = [0.0, 0.0, 0.0]
    tr = Tracker(traj, mode="hybrid", kx=1.7, ky=a.ky, kphi=a.kphi, v_roue_max=a.v_roue_max)
    E, PHI, VC, WC = [], [], [], []
    for _ in range(int(200 / TS)):
        v_c, w_c, info = tr.step(tuple(pose), TS)
        if info["state"] == "TRACK":
            E.append(math.hypot(info["xe"], info["ye"]))
            PHI.append(abs(info["phie"]))
            VC.append(v_c)
            WC.append(w_c)
        if tr.t_engage is not None and tr.state == "TRACK" and tr.s >= duration:
            break
        for _ in range(round(TS / DT)):
            v, w = ax_v.step(v_c), ax_w.step(w_c)
            if a.roue_max > 0:
                vr = max(-a.roue_max, min(a.roue_max, v + w * L / 2))
                vl = max(-a.roue_max, min(a.roue_max, v - w * L / 2))
                v, w = (vr + vl) / 2, (vr - vl) / L
            pose[0] += v * math.cos(pose[2]) * DT
            pose[1] += v * math.sin(pose[2]) * DT
            pose[2] += w * DT
    return E, PHI, VC, WC


# (nom, trajectoire, duree, reel : erreur moy mm, max mm, cap moy deg)
CAS = [
    ("cercle R=0.3 v=0.12", lambda: Circle(0, 0, 0, 0.3, 0.12), 40, (7, 21, 1.1)),
    ("cercle R=0.2 v=0.10", lambda: Circle(0, 0, 0, 0.2, 0.10), 30, (9, 20, 1.9)),
    ("cercle R=0.3 v=0.15", lambda: Circle(0, 0, 0, 0.3, 0.15), 40, (66, 85, 12.6)),
    ("huit a=0.4 W=0.2", lambda: Eight(0, 0, 0, 0.4, 0.2), 35, (8, 22, 2.0)),
]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--klin", type=float, default=0.94, help="0.998 mesure en ligne droite ; 0.94 en courbe")
    p.add_argument("--tdlin", type=float, default=0.11)
    p.add_argument("--taulin", type=float, default=0.06)
    p.add_argument("--kang", type=float, default=0.949)
    p.add_argument("--tdang", type=float, default=0.04)
    p.add_argument("--tauang", type=float, default=0.09)
    p.add_argument("--roue-max", type=float, default=0.197, help="plafond reel d'une roue (0 = aucun)")
    p.add_argument("--v-roue-max", type=float, default=0.20, help="saturation du controleur")
    p.add_argument("--ky", type=float, default=30.0)
    p.add_argument("--kphi", type=float, default=6.0)
    a = p.parse_args()
    print(f"modele : lineaire K={a.klin} td={a.tdlin} tau={a.taulin} ; "
          f"angulaire K={a.kang} td={a.tdang} tau={a.tauang} ; plafond roue {a.roue_max} m/s")
    print(f"gains Kanayama : ky={a.ky}, kphi={a.kphi}\n")
    print(f"{'essai':22s} | {'erreur moy (mm)':>16s} | {'erreur max (mm)':>16s} | {'cap moy (deg)':>14s}")
    print(f"{'':22s} | {'sim':>7s} {'reel':>8s} | {'sim':>7s} {'reel':>8s} | {'sim':>6s} {'reel':>7s}")
    for nom, mk, dur, (rm, rx, rc) in CAS:
        E, PHI, VC, WC = simulate(mk(), dur, a)
        em, ex = 1000 * sum(E) / len(E), 1000 * max(E)
        cm = math.degrees(sum(PHI) / len(PHI))
        print(f"{nom:22s} | {em:7.1f} {rm:8d} | {ex:7.1f} {rx:8d} | {cm:6.1f} {rc:7.1f}")


if __name__ == "__main__":
    main()
