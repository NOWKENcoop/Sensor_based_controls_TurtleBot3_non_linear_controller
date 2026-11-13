#!/usr/bin/env python3
"""
odom_sol.py - valeurs ATTENDUES pour la mesure au sol (validation de l'odometrie).

Lit un log (tracking_node.py ou essai_echelon.py) et donne ce que l'odometrie dit du deplacement
entre le depart et l'arret du robot. Tu compares ensuite a ce que tu mesures au ruban.

Position finale : le log s'arrete au dernier ordre, mais le robot continue ~1,5 cm. Pour comparer ce qui
est comparable, lance ce script APRES l'arret du robot, avec --ros : il lit la position /odom finale
(ros2 topic echo /odom --once) au lieu de la derniere ligne du log. Sans --ros ou si ros2 est absent,
il utilise la derniere ligne du log (et le dit).

Usage :
    python3 odom_sol.py reel_3tours_sol2.csv --ros          # essai des 3 tours
    python3 odom_sol.py sol_distance.csv --ros               # essai de distance en ligne droite
    python3 odom_sol.py LOG --final X Y                      # position finale saisie a la main (m)
"""
import argparse
import csv
import math
import re
import subprocess


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def read_ros_final():
    """Position /odom courante via ros2 ; None si impossible."""
    try:
        out = subprocess.run(["ros2", "topic", "echo", "/odom", "--once", "--field", "pose.pose.position"],
                             capture_output=True, text=True, timeout=15).stdout
    except Exception:
        return None
    return parse_xy(out)


def parse_xy(txt):
    mx = re.search(r"^\s*x:\s*([-+0-9.eE]+)", txt, re.M)
    my = re.search(r"^\s*y:\s*([-+0-9.eE]+)", txt, re.M)
    return (float(mx.group(1)), float(my.group(1))) if mx and my else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--ros", action="store_true", help="lire la position /odom finale (robot arrete)")
    ap.add_argument("--final", nargs=2, type=float, metavar=("X", "Y"), help="position finale a la main (m)")
    a = ap.parse_args()

    R = list(csv.DictReader(open(a.log)))
    track = "state" in R[0]
    if track:
        R = [r for r in R if r["state"] == "TRACK"]          # le log s'arrete au dernier ordre de suivi
        start = R[0]
    else:
        start = R[0]
    x0, y0, ph0 = float(start["x"]), float(start["y"]), float(start["phi"])
    last = R[-1]
    xl, yl, phl = float(last["x"]), float(last["y"]), float(last["phi"])
    fin, src = (xl, yl), ("derniere ligne du log (le robot a encore avance de ~1,5 cm apres le dernier ordre)"
                          if track else "derniere ligne du log (robot deja a l'arret)")
    if a.final:
        fin, src = tuple(a.final), "valeur saisie a la main"
    elif a.ros:
        p = read_ros_final()
        if p:
            fin, src = p, "/odom lu apres l'arret du robot"
        else:
            print("(ros2 injoignable : essaie  source ~/projet_fntsm/env.sh  puis relance ; "
                  "sinon utilise --final X Y)\n")

    # longueur parcourue selon l'odometrie (somme des increments)
    pts = [(float(r["x"]), float(r["y"])) for r in R]
    L = sum(math.hypot(b[0] - c[0], b[1] - c[1]) for c, b in zip(pts, pts[1:]))
    d = math.hypot(fin[0] - x0, fin[1] - y0)
    dphi = math.degrees(wrap(phl - ph0))
    print(f"fichier : {a.log}  ({'suivi de trajectoire' if track else 'essai d echelon'})")
    print(f"depart  : x = {x0:.4f}  y = {y0:.4f}  cap = {math.degrees(ph0):.1f} deg")
    print(f"arrivee : x = {fin[0]:.4f}  y = {fin[1]:.4f}   [{src}]")
    print(f"longueur parcourue selon l'odometrie : {L:.3f} m\n")
    if track:
        print("=== ESSAI DES TROIS TOURS ===")
        print(f"ecart depart -> arrivee selon l'odometrie : {1000 * d:.1f} mm")
        print("A MESURER au ruban : la meme chose sur le sol (scotch de depart -> position finale), "
              "roue gauche et roue droite, puis moyenne.")
        print(f"\nSi l'odometrie est juste : ecart au sol ~ {1000 * d:.0f} mm, a +/- 5 mm pres.")
        print(f"Lecture : l'ecart au sol ~ longueur parcourue x erreur d'echelle de l'odometrie, donc")
        print(f"   erreur d'echelle ~ (ecart au sol - ecart odometrie) / {L:.2f} m")
        for g in (5, 10, 20, 30, 60):
            print(f"   ecart supplementaire de {g:3d} mm -> erreur d'echelle ~ {100 * g / 1000 / L:.2f} %")
    else:
        print("=== ESSAI DE DISTANCE ===")
        print(f"deplacement depart -> arrivee selon l'odometrie : {d:.3f} m")
        print("A MESURER au ruban : distance entre le point de depart et le point d'arrivee (meme point du robot).")
        print(f"\nSi l'odometrie est juste : {d:.3f} m, a +/- 0,005 m pres (1 a 3 % d'ecart est normal).")
        print(f"rapport reel / odometrie = ta_mesure / {d:.3f}")
        print(f"   (ex. mesure {d * 1.01:.3f} m -> 1,010 ; mesure {d * 0.97:.3f} m -> 0,970)")


if __name__ == "__main__":
    main()
