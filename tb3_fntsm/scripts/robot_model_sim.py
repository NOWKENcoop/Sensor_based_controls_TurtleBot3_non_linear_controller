#!/usr/bin/env python3
"""
robot_model_sim.py - simulation du TurtleBot3 Burger REEL identifie (essais d'echelon),
pilote par le MEME code que le robot (tracking_core.Tracker : Kanayama + approche).

Modele par axe (identifie le 13/11 sur CO-ROBOT09, 3 essais) :
        v(t) = K * u(t - td) filtre par 1/(tau s + 1)
    lineaire : K = 0.997, td = 0.11 s, tau = 0.06 s
    (td + tau ~ 165 ms)
    angulaire: K = 0.947, td = 0.04 s, tau = 0.09 s   (td + tau ~ 130 ms)
Interface de commande : le noeud TurtleBot3 envoie v et w a la carte en ENTIERS DE CENTIEMES
(int32(v * 100)), donc tronques vers zero : resolution 0.01 m/s et 0.01 rad/s, perte moyenne
~0.005. Les echelons (0.10, 0.12, 0.43, 0.5) sont des valeurs rondes et passent sans perte ;
le suivi envoie des valeurs continues et perd en moyenne ~4 % sur v. Avec cette troncature et les
gains MESURES aux echelons (sans reglage), la simulation reproduit les 4 essais de suivi.
(hypothese tres probable mais a confirmer : voir essai v_step:=0.129 sur le robot)
Pose /odom vieillie de 40 ms.
Plafond de vitesse par roue (mesure : ~0.197 m/s) : chaque roue est ecretee.
L'odometrie est supposee exacte (les erreurs reelles sont mesurees dans le repere odom).

Resultats de validation (13/11) : avec ces parametres le simulateur reproduit les 4 essais de suivi ET
l'essai a 0.15 m/s avec v_roue_max 0.22 (66 mm sim / 69 mm reel). Sans le plafond physique de roue
(--roue-max 0), le cercle R=0.3 a 0.15 m/s donnerait ~6 mm : c'est ce plafond (~0.197 m/s) qui
limite ce cas, pas le controleur.
Usage :
    python3 robot_model_sim.py                  # 4 essais de reference : simulation vs reel
    python3 robot_model_sim.py --roue-max 0     # sans plafond de roue
    python3 robot_model_sim.py --klin 0.94      # tester un autre gain lineaire
    python3 robot_model_sim.py --comp sd        # compensation de la troncature (none | round | sd)
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tracking_core import Circle, Eight, Tracker, CmdQuantizer  # noqa: E402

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
    comp = CmdQuantizer(a.comp)
    hist = [tuple(pose)] * (max(0, round(a.pose_delay / DT)) + 1)   # poses passees : age de /odom
    tr = Tracker(traj, mode="hybrid", kx=1.7, ky=a.ky, kphi=a.kphi, v_roue_max=a.v_roue_max)
    E, PHI, VC, WC, ET = [], [], [], [], []
    for _ in range(int(200 / TS)):
        s_before = tr.s
        v_c, w_c, info = tr.step(hist[0], TS)          # le controleur voit une pose vieillie
        v_req, w_req = v_c, w_c                         # commande demandee (celle du log reel)
        v_c, w_c = comp(v_c, w_c)                       # compensation cote commande (nouveau)
        if a.quant:                                     # robot : int32(v * 100), troncature vers zero
            v_c, w_c = int(v_c * 100) / 100.0, int(w_c * 100) / 100.0
        if info["state"] == "TRACK":
            xe_t, ye_t = tr.kanayama(tuple(pose), traj.ref(s_before))[2][:2]   # erreur VRAIE
            ET.append(math.hypot(xe_t, ye_t))
            E.append(math.hypot(info["xe"], info["ye"]))
            PHI.append(abs(info["phie"]))
            VC.append(v_req)
            WC.append(w_req)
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
            hist.append(tuple(pose))
            hist.pop(0)
    return E, PHI, VC, WC, ET


# (nom, trajectoire, duree, reel : erreur moy mm, max mm, cap moy deg)
CAS = [
    ("cercle R=0.3 v=0.12", lambda: Circle(0, 0, 0, 0.3, 0.12), 40, (7, 21, 1.1, 0.129)),
    ("cercle R=0.2 v=0.10", lambda: Circle(0, 0, 0, 0.2, 0.10), 30, (9, 20, 1.9, 0.110)),
    ("cercle R=0.3 v=0.15", lambda: Circle(0, 0, 0, 0.3, 0.15), 40, (66, 85, 12.6, None)),
    ("huit a=0.4 W=0.2", lambda: Eight(0, 0, 0, 0.4, 0.2), 35, (8, 22, 2.0, None)),
]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--klin", type=float, default=0.997, help="gain lineaire mesure aux echelons")
    p.add_argument("--tdlin", type=float, default=0.11)
    p.add_argument("--taulin", type=float, default=0.06)
    p.add_argument("--kang", type=float, default=0.947)
    p.add_argument("--tdang", type=float, default=0.04)
    p.add_argument("--tauang", type=float, default=0.09)
    p.add_argument("--pose-delay", type=float, default=0.04,
                   help="age de la pose /odom vue par le controleur (s)")
    p.add_argument("--quant", type=int, default=1,
                   help="1 = troncature des commandes au centieme (int32(v*100)) comme le noeud TurtleBot3 ; 0 = aucune")
    p.add_argument("--comp", choices=["none", "round", "sd"], default="none",
                   help="compensation de la troncature cote commande (CmdQuantizer)")
    p.add_argument("--roue-max", type=float, default=0.197, help="plafond reel d'une roue (0 = aucun)")
    p.add_argument("--v-roue-max", type=float, default=0.20, help="saturation du controleur")
    p.add_argument("--ky", type=float, default=30.0)
    p.add_argument("--kphi", type=float, default=6.0)
    a = p.parse_args()
    print(f"modele : lineaire K={a.klin} td={a.tdlin} tau={a.taulin} ; "
          f"angulaire K={a.kang} td={a.tdang} tau={a.tauang} ; plafond roue {a.roue_max} m/s")
    print(f"gains Kanayama : ky={a.ky}, kphi={a.kphi}\n")
    print(f"age de la pose vue par le controleur : {a.pose_delay * 1000:.0f} ms\n")
    print(f"{'essai':22s} | {'erreur moy (mm)':>16s} | {'erreur max (mm)':>16s} | {'cap moy (deg)':>14s} | {'v_cmd moy':>9s} | erreur vraie")
    print(f"{'':22s} | {'sim':>7s} {'reel':>8s} | {'sim':>7s} {'reel':>8s} | {'sim':>6s} {'reel':>7s} | {'sim':>4s} {'reel':>5s} | moy (mm)")
    for nom, mk, dur, (rm, rx, rc, rv) in CAS:
        E, PHI, VC, WC, ET = simulate(mk(), dur, a)
        em, ex = 1000 * sum(E) / len(E), 1000 * max(E)
        cm = math.degrees(sum(PHI) / len(PHI))
        print(f"{nom:22s} | {em:7.1f} {rm:8d} | {ex:7.1f} {rx:8d} | {cm:6.1f} {rc:7.1f} | "
              f"{sum(VC) / len(VC):.3f} {('%5.3f' % rv) if rv else '   - '} | {1000 * sum(ET) / len(ET):6.1f}")


if __name__ == "__main__":
    main()
