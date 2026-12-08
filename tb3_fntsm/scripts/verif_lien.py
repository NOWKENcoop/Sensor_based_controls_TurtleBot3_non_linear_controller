#!/usr/bin/env python3
"""
verif_lien.py - la liaison avec le robot (/odom) est-elle assez bonne pour un essai ?  (feu vert / feu rouge)

NE COMMANDE RIEN : s'abonne a /odom, mesure pendant --duree s (6 par defaut) la cadence moyenne et le PLUS LONG intervalle entre
deux messages, comme `ros2 topic hz /odom` mais avec un verdict.
  OK si cadence >= --min-hz (18 Hz ; normal sur ce robot : 19,8 a 20,0 Hz) ET plus long intervalle <= --max-gap (0,15 s ; normal : 0,04 a 0,07 s).
  Le noeud de suivi, lui, arrete le robot si /odom reste fige 1,0 s : le 04/12, un robot trop eloigne du PC donnait 10 a 13 Hz et des trous de 0,9 a 1,4 s.

Usage (dans le dossier des scripts, apres  source ~/projet_fntsm/env.sh ; robot lance) :
    python3 verif_lien.py                      # 6 s de mesure, a refaire apres chaque deplacement du robot ou du PC
    python3 verif_lien.py --duree 60           # mesure longue : liste les trous (quand la liaison decroche)
Code de sortie : 0 = OK ; 1 = liaison insuffisante (ou aucun /odom recu) ; 2 = mesure impossible (ROS absent, erreur).
run_campagne.sh l'appelle avant CHAQUE essai (LIEN=0 pour s'en passer) et attend que la liaison soit bonne.
"""
import argparse
import sys
import time


def evaluer(t, t_fin, min_hz=18.0, max_gap=0.15):
    """t : instants de reception (s, croissants) ; t_fin : instant de fin de la mesure.
    Renvoie (hz, plus_long_intervalle, ok, texte). La mesure commence au premier message (la decouverte DDS ne compte pas) ;
    l'intervalle entre le dernier message et la fin compte (liaison qui se coupe pendant la mesure)."""
    if len(t) < 3:
        return 0.0, float("inf"), False, f"{len(t)} message(s) /odom recu(s) : liaison absente ou bringup non lance"
    hz = (len(t) - 1) / (t[-1] - t[0])
    trous = [b - a for a, b in zip(t, t[1:])] + [t_fin - t[-1]]
    gmax = max(trous)
    ok = hz >= min_hz and gmax <= max_gap
    txt = f"/odom : {hz:.1f} Hz en moyenne, plus long intervalle {gmax:.2f} s  ->  " + (
        "LIAISON OK" if ok else f"LIAISON INSUFFISANTE (il faut >= {min_hz:g} Hz et <= {max_gap:g} s)")
    return hz, gmax, ok, txt


def trous_longs(t, t_fin, seuil=0.15):
    """Liste (instant du debut du trou, en s depuis le 1er message ; duree du trou) pour chaque intervalle > seuil : montre QUAND la liaison decroche
    (des trous espaces regulierement, par exemple toutes les 20 s, orientent vers une cause periodique, comme un balayage Wi-Fi)."""
    pts = list(t) + [t_fin]
    return [(a - t[0], b - a) for a, b in zip(pts, pts[1:]) if b - a > seuil]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duree", type=float, default=6.0, help="duree de la mesure apres le 1er message (s)")
    ap.add_argument("--min-hz", type=float, default=18.0)
    ap.add_argument("--max-gap", type=float, default=0.15)
    ap.add_argument("--attente", type=float, default=6.0, help="attente maximale du 1er message (s)")
    a = ap.parse_args()
    try:
        import rclpy
        from nav_msgs.msg import Odometry
        rclpy.init()
        node = rclpy.create_node("verif_lien")
        t = []
        node.create_subscription(Odometry, "/odom", lambda m: t.append(time.monotonic()), 10)     # meme QoS que tracking_node.py
        debut = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if t and now - t[0] >= a.duree:
                break
            if not t and now - debut >= a.attente:
                break
        t_fin = time.monotonic()
        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:                                           # ROS absent, environnement non charge...
        print(f"verif_lien : mesure impossible ({type(e).__name__}: {e})")
        return 2
    hz, gmax, ok, txt = evaluer(t, t_fin, a.min_hz, a.max_gap)
    print(txt)
    longs = trous_longs(t, t_fin, a.max_gap) if len(t) >= 3 else []
    if longs:
        print(f"  {len(longs)} trou(s) de plus de {a.max_gap:g} s : " + ", ".join(f"{d:.2f} s a t = {t0:.1f} s" for t0, d in longs[:12])
              + (" ..." if len(longs) > 12 else ""))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
