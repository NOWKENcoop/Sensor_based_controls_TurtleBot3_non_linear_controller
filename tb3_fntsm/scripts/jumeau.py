#!/usr/bin/env python3
"""
jumeau.py - JUMEAU NUMERIQUE du robot : execute le VRAI tracking_node.py (avec un rclpy factice) sur le modele du
TurtleBot3 identifie le 13/11 (retard pur + 1er ordre par axe, troncature au centieme, plafond de roue, pose /odom
vieillie de 40 ms, bruit de la vitesse /odom). C'est le meme code de commande que sur le robot : seuls le robot et
ROS sont remplaces. Sur les 12 cases (cas x config) de la phase 1 reelle, l'erreur moyenne du jumeau est a 1,0 mm au plus de celle du
robot, la deviation de vitesse a 0,001 pres (README, outil de visualisation).

Ce n'est PAS Gazebo : Gazebo n'a ni le retard, ni la troncature, ni le bruit de /odom identifies sur CO-ROBOT09.
Le jumeau est donc plus proche du robot reel que la simulation Gazebo par defaut (a dire dans le rapport).

Sortie : un CSV au format exact des logs du robot (utilisable par analyse_campagne.py, compare_fntsm.py, live_view.py).
Rien de ROS n'est necessaire : ce script tourne sans ROS.

Les parametres sont ceux du noeud (memes noms, memes valeurs). Trois facons de les donner, par ordre de priorite croissante :
    --campagne cas:config        les parametres exacts de run_campagne.sh (ex. gain_w:fntsm_dob)
    --config fichier.json        un dictionnaire de parametres (celui que publie le noeud avec viz:=true)
    --ros-args -p nom:=valeur    comme pour le noeud (a mettre EN DERNIER)

Exemples :
    python3 jumeau.py --campagne gain_w:fntsm_dob --out jumeau_gain_w.csv
    python3 jumeau.py --out j.csv --pose0 0.5,1.0,0.3 --ros-args -p traj:=circle -p anchor:=robot -p radius:=0.3 \\
        -p v_ref:=0.12 -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true \\
        -p inner_loop:=fntsm_dob -p corr_tau:=0.2 -p dvd_tau:=0.3 -p pert_w_bias:=0.06 -p pert_t0:=10.0 -p pert_t1:=25.0
--pose0 x,y,phi : pose initiale du robot dans le repere odom (avec anchor:=robot, la trajectoire s'y ancre ; defaut 0,0,0).
    Si x ou y est negatif, ecrire --pose0=-0.5,1.0,0.3 (avec le signe =).
"""
import argparse
import csv
import json
import math
import os
import random
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


# ---------------------------------------------------------------------------------------------------------------
# Parametres des essais de la campagne : COPIE EXACTE de run_campagne.sh (B, F, case_args, cfg_args)
# ---------------------------------------------------------------------------------------------------------------
def campagne_params(cas, cfg, forme="cercle"):
    """forme : "cercle" (3 tours, 47,1 s) ou "huit" (2 huits, 62,8 s : le robot revient a son point de depart)."""
    if forme in ("cercle", "circle"):
        p = dict(traj="circle", anchor="robot", radius=0.3, v_ref=0.12, ky=30.0, kphi=6.0, rate=20.0, duration=47.1,
                 quant_mode="sd", log_extra=True)
    elif forme in ("huit", "eight"):
        p = dict(traj="eight", anchor="robot", a=0.4, W=0.2, ky=30.0, kphi=6.0, rate=20.0, duration=62.8,
                 quant_mode="sd", log_extra=True)
    else:
        raise SystemExit(f"forme inconnue : {forme} (attendu : cercle ou huit)")
    cases = {
        "nominal": {}, "charge": {}, "tapis": {}, "seuil": {}, "souffle": {}, "poussee": {},
        # souffleur Makita tenu a la main, rafales de 1 s toutes les 4 s signalees par le noeud (rien n'est applique)
        "souffle_rafales": dict(pert_cue=True, pert_t0=5.0, pert_t1=1000.0, pert_period=4.0, pert_on=1.0),
        "biais_w": dict(pert_w_bias=0.06, pert_t0=10.0, pert_t1=25.0),
        "gain_w": dict(pert_w_gain=0.8, pert_t0=10.0, pert_t1=1000.0),
        "gain_v": dict(pert_v_gain=0.8, pert_t0=10.0, pert_t1=1000.0),
        "choc_w": dict(pert_w_bias=0.3, pert_t0=15.0, pert_t1=15.6),
        "choc_w02": dict(pert_w_bias=0.3, pert_t0=15.0, pert_t1=15.2),
        # perturbations REPETEES pendant le parcours, a partir de 5 s : 11 chocs / 9 rafales sur 47,1 s
        "chocs_w": dict(pert_w_bias=0.3, pert_t0=5.0, pert_t1=1000.0, pert_period=4.0, pert_on=0.4),
        "rafales_w": dict(pert_w_bias=0.1, pert_t0=5.0, pert_t1=1000.0, pert_period=5.0, pert_on=1.5),
        # chocs repetes plus forts (visibles dans RViz) : +0,6 / +1,0 rad/s sur w pendant 1 s toutes les 4 s
        "chocs_moy": dict(pert_w_bias=0.6, pert_t0=5.0, pert_t1=1000.0, pert_period=4.0, pert_on=1.0),
        "chocs_fort": dict(pert_w_bias=1.0, pert_t0=5.0, pert_t1=1000.0, pert_period=4.0, pert_on=1.0),
    }
    F = dict(corr_tau=0.2, dvd_tau=0.3)
    cfgs = {
        "sans": dict(inner_loop="none"),
        "ff": dict(inner_loop="ff", dvd_tau=0.3),
        "fntsm": dict(inner_loop="fntsm", **F),
        "dob": dict(inner_loop="dob", dvd_tau=0.3, dob_tau=0.3),
        "fntsm_dob": dict(inner_loop="fntsm_dob", dob_tau=0.3, **F),
    }
    if cas not in cases:
        raise SystemExit(f"cas inconnu : {cas} (attendu : {', '.join(cases)})")
    if cfg not in cfgs:
        raise SystemExit(f"config inconnue : {cfg} (attendu : {', '.join(cfgs)})")
    p.update(cases[cas])
    p.update(cfgs[cfg])
    return p


# ---------------------------------------------------------------------------------------------------------------
# rclpy factice (installe seulement dans CE processus, au moment de simuler : ne jamais importer ce module dans un
# processus qui utilise le vrai rclpy sans passer par campagne_params seule)
# ---------------------------------------------------------------------------------------------------------------
def _install_fakes():
    class V3:
        def __init__(self):
            self.x = self.y = self.z = 0.0

    class Quat:
        def __init__(self):
            self.x = self.y = self.z = 0.0
            self.w = 1.0

    class Pose:
        def __init__(self):
            self.position, self.orientation = V3(), Quat()

    class Odometry:
        def __init__(self):
            self.pose = types.SimpleNamespace(pose=Pose())
            self.twist = types.SimpleNamespace(twist=types.SimpleNamespace(linear=V3(), angular=V3()))

    class Twist:
        def __init__(self):
            self.linear, self.angular = V3(), V3()

    class TwistStamped:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.twist = Twist()

    class FakeParam:
        def __init__(self, v):
            self.value = v

    class Clock:
        t = 0.0

    class FakeNode:
        overrides = {}
        last_cmd = (0.0, 0.0)

        def __init__(self, name):
            self._p = {}
            self.timer_cb = None

        def declare_parameter(self, n, v):
            ov = FakeNode.overrides.get(n, v)
            if isinstance(ov, str) and not isinstance(v, str):          # "-p k:=valeur" : conversion selon le defaut du noeud
                if isinstance(v, bool):
                    ov = ov.strip().lower() in ("1", "true", "yes", "oui")
                elif isinstance(v, int):
                    ov = int(ov)
                else:
                    ov = float(ov)
            elif isinstance(v, float) and isinstance(ov, int) and not isinstance(ov, bool):
                ov = float(ov)                                           # plus tolerant que rclpy (20 -> 20.0)
            elif type(ov) is not type(v):
                raise TypeError(f"parametre {n} : type {type(ov).__name__} au lieu de {type(v).__name__}")
            self._p[n] = FakeParam(ov)

        def get_parameter(self, n):
            return self._p[n]

        def create_subscription(self, typ, topic, cb, qos):
            self.odom_cb = cb

        def create_timer(self, per, cb):
            self.timer_cb = cb

        def create_publisher(self, typ, topic, qos):
            class Pub:
                def publish(self, msg):
                    tw = msg.twist if hasattr(msg, "twist") else msg
                    FakeNode.last_cmd = (tw.linear.x, tw.angular.z)

                def get_subscription_count(self):
                    return 1
            return Pub()

        def get_subscriptions_info_by_topic(self, topic):
            return [types.SimpleNamespace(topic_type="geometry_msgs/msg/Twist")]

        def get_clock(self):
            class C:
                def now(self_):
                    class N:
                        nanoseconds = int(Clock.t * 1e9)

                        def to_msg(s):
                            return None
                    return N()
            return C()

        def get_logger(self):
            class Lg:
                def info(s, m): pass
                def warn(s, m): pass
                def error(s, m): pass
            return Lg()

        def destroy_node(self):
            pass

    mods = {}
    for name in ("rclpy", "rclpy.node", "rclpy.signals", "nav_msgs", "nav_msgs.msg", "geometry_msgs", "geometry_msgs.msg"):
        mods[name] = types.ModuleType(name)
    mods["rclpy.node"].Node = FakeNode
    mods["rclpy.signals"].SignalHandlerOptions = types.SimpleNamespace(NO=0)
    mods["nav_msgs.msg"].Odometry = Odometry
    mods["geometry_msgs.msg"].Twist, mods["geometry_msgs.msg"].TwistStamped = Twist, TwistStamped
    sys.modules.update(mods)
    return FakeNode, Clock, Odometry


PAT = [-0.15, -0.15, 0.30]          # motif de periode 3 de la vitesse /odom reelle (mesure sur le robot)


def simulate(params, out, pose0=(0.0, 0.0, 0.0), seed=1, pose_noise=0.001, tmax=120.0):
    """Execute le vrai tracking_node sur la plante identifiee ; ecrit le log CSV dans `out`. Retourne (lignes, n_track)."""
    FakeNode, Clock, Odometry = _install_fakes()
    import time as _time
    _time.sleep = lambda s: None                       # node.stop() attend 0,5 s en vrai : inutile ici
    import tracking_node as TN                         # le vrai fichier
    from robot_model_sim import Axe, DT, TS, L

    pr = dict(params)
    pr.update(viz=False, log_path=out)
    FakeNode.overrides = pr
    Clock.t = 100.0
    node = TN.TrackingNode()
    rng = random.Random(seed)
    ax_v, ax_w = Axe(0.997, 0.11, 0.06), Axe(0.947, 0.04, 0.09)       # identification du 13/11
    pose = [float(pose0[0]), float(pose0[1]), float(pose0[2])]
    hist = [tuple(pose)] * (round(0.04 / DT) + 1)                     # pose /odom vieillie de 40 ms
    v_real = w_real = 0.0
    k = 0
    t_end = Clock.t + tmax
    while Clock.t < t_end and not node.done:
        m = Odometry()
        x, y, ph = hist[0]
        x += rng.gauss(0, pose_noise)
        y += rng.gauss(0, pose_noise)
        ph += rng.gauss(0, 2 * pose_noise)
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(ph / 2), math.cos(ph / 2)
        pat = PAT[k % 3]
        m.twist.twist.linear.x = v_real * (1 + pat + rng.gauss(0, 0.05)) + rng.gauss(0, 0.002)
        m.twist.twist.angular.z = w_real * (1 + pat + rng.gauss(0, 0.05)) + rng.gauss(0, 0.004)
        node.odom_cb(m)
        node.timer_cb()
        v_c, w_c = FakeNode.last_cmd
        v_c, w_c = int(v_c * 100) / 100.0, int(w_c * 100) / 100.0     # le robot tronque au centieme (int32(v*100))
        for _ in range(round(TS / DT)):
            v, w = ax_v.step(v_c), ax_w.step(w_c)
            vr = max(-0.197, min(0.197, v + w * L / 2))                # plafond d'une roue (mesure : ~0,197 m/s)
            vl = max(-0.197, min(0.197, v - w * L / 2))
            v_real, w_real = (vr + vl) / 2, (vr - vl) / L
            pose[0] += v_real * math.cos(pose[2]) * DT
            pose[1] += v_real * math.sin(pose[2]) * DT
            pose[2] += w_real * DT
            hist.append(tuple(pose))
            hist.pop(0)
        Clock.t += TS
        k += 1
    n0 = 0
    while not node.finished and n0 < 100:
        node.timer_cb()
        Clock.t += TS
        n0 += 1
    node.stop()
    rows = list(csv.reader(open(out)))
    return rows, sum(1 for r in rows[1:] if r[1] == "TRACK")


def parse(argv):
    if "--ros-args" in argv:
        i = argv.index("--ros-args")
        own, ros = argv[:i], argv[i + 1:]
    else:
        own, ros = argv, []
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="jumeau.csv")
    ap.add_argument("--campagne", default=None, help="cas:config[:forme] (ex. gain_w:fntsm_dob ou chocs_w:fntsm_dob:huit), "
                                                       "parametres de run_campagne.sh (FORME=huit pour le huit)")
    ap.add_argument("--config", default=None, help="JSON : dictionnaire de parametres, ou la config publiee par le noeud")
    ap.add_argument("--pose0", default=None, help="x,y,phi initiaux du robot (repere odom)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--pose-noise", type=float, default=0.001, help="bruit de la pose /odom (m)")
    ap.add_argument("--tmax", type=float, default=120.0)
    a = ap.parse_args(own)
    params, pose0 = {}, None
    if a.campagne:
        params.update(campagne_params(*a.campagne.split(":")))      # cas:config[:cercle|huit]
    if a.config:
        cfg = json.load(open(a.config))
        params.update(cfg.get("params", cfg))
        pose0 = cfg.get("pose0", pose0)
    i = 0
    while i < len(ros):
        if ros[i] == "-p" and i + 1 < len(ros) and ":=" in ros[i + 1]:
            k, v = ros[i + 1].split(":=", 1)
            params[k] = v
            i += 2
        else:
            raise SystemExit(f"argument inattendu apres --ros-args : {ros[i]}")
    if a.pose0:
        pose0 = [float(x) for x in a.pose0.split(",")]
    return a, params, pose0 or [0.0, 0.0, 0.0]


def main():
    a, params, pose0 = parse(sys.argv[1:])
    if not params:
        raise SystemExit("aucun parametre : utiliser --campagne, --config ou --ros-args -p ...")
    rows, ntrk = simulate(params, a.out, pose0, a.seed, a.pose_noise, a.tmax)
    head = rows[0]
    e = [1000 * math.hypot(float(r[head.index("xe")]), float(r[head.index("ye")])) for r in rows[1:] if r[1] == "TRACK"]
    print(f"{a.out} : {len(rows) - 1} lignes, {ntrk} en suivi, erreur loggee moyenne (tout le suivi) {sum(e) / len(e):.1f} mm, "
          f"max {max(e):.1f} mm")


if __name__ == "__main__":
    main()
