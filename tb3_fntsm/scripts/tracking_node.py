#!/usr/bin/env python3
"""
tracking_node.py - noeud ROS 2 : suivi de trajectoire (Kanayama + approche) pour TurtleBot3.

Lit /odom, publie /cmd_vel. Le type du message depend de l'installation :
  - Humble + Gazebo Classic : geometry_msgs/Twist
  - Jazzy  + Gazebo Harmonic : geometry_msgs/TwistStamped
Par defaut (cmd_type:=auto) le noeud lit le type attendu par l'abonne de /cmd_vel.

Chaine de commande (identique a inner_loop_robot_sim.py) :
    Tracker.step (Kanayama) -> [inner_loop] boucle interne (inner_loop.py) -> saturation roues
    -> [pert_*] perturbation injectee -> saturation roues -> [quant_mode] quantification -> /cmd_vel
inner_loop : none (aucune) | ff (inversion du modele seule) | fntsm (inversion + terme glissant de l'article adapte)
             | dob (inversion + observateur de perturbation) | fntsm_dob (les trois).
L'observateur (dob_tau) est une extension du projet, absente du resume de l'article.
Par defaut (inner_loop:=none, quant_mode:=none, pas de perturbation) : v_cmd = vd, comportement historique,
en-tete du log inchange. Les colonnes vd, wd, v_meas, w_meas, v_sent, w_sent sont ajoutees au log
des qu'une boucle interne, une perturbation ou log_extra:=true est active.
ATTENTION : rclpy refuse un entier pour un parametre decimal -> ecrire rate:=20.0, pert_t0:=10.0, etc.

Securite : en phase TRACK, si le contenu de /odom (pose et vitesses) ne change plus pendant odom_timeout s
(1 s par defaut ; 0 = desactive), le noeud arrete le robot, garde le log et sort avec le code 3.
Depart synchronise : avec  wait_go:=true  le noeud construit la trajectoire, publie sa configuration (si viz:=true) puis
ATTEND un message sur /tracking/go (std_msgs/Empty) avant de commander quoi que ce soit : le robot reste immobile.
Sert a faire partir au meme instant le robot reel et le robot Gazebo (gazebo_viz.py --sim, touche Entree).
Visualisation : avec  viz:=true  le noeud publie la trajectoire et l'etat (std_msgs/String JSON, topics /tracking/config
et /tracking/state) pour live_view.py. N'agit ni sur la commande ni sur le log (viz:=false par defaut).
Arret : a la fin de 'duration' s de suivi, ou sur Ctrl+C, le noeud publie une
vitesse nulle plusieurs fois PUIS se ferme. (Avant : le gestionnaire Ctrl+C de
rclpy fermait le contexte avant l'envoi du zero -> le robot gardait sa
derniere commande et continuait de tourner.)

Lancement (Gazebo deja lance, avec use_sim_time) :
    cd ~/ros2_ws/src/tb3_fntsm/scripts
    python3 tracking_node.py --ros-args -p use_sim_time:=true \
        -p traj:=circle -p x0:=0.3 -p y0:=0.0 -p phi0_deg:=90.0 -p mode:=hybrid
"""
import csv
import json
import math
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped
from tracking_core import Circle, Eight, Tracker, CmdQuantizer, Perturbation, fenetre_active, debuts_rafales
from inner_loop import InnerLoop, MovingAverage3


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def position_vs_trajectoire(pts, q):
    """(dans, dist) : le point q est-il DANS la surface delimitee par la trajectoire (regle pair-impair sur la polyligne fermee ; pour un huit :
    les deux boucles) et a quelle distance (m) du point le plus proche de la trajectoire."""
    n_croise, best = 0, float("inf")
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % len(pts)]
        if (y1 > q[1]) != (y2 > q[1]) and q[0] < x1 + (q[1] - y1) * (x2 - x1) / (y2 - y1):
            n_croise += 1
        vx, vy = x2 - x1, y2 - y1
        s = max(0.0, min(1.0, ((q[0] - x1) * vx + (q[1] - y1) * vy) / max(vx * vx + vy * vy, 1e-12)))
        best = min(best, math.hypot(q[0] - x1 - s * vx, q[1] - y1 - s * vy))
    return n_croise % 2 == 1, best


class TrackingNode(Node):
    def __init__(self):
        super().__init__("tracking_node")
        self._pnames = []
        def P(n, v):
            self._pnames.append(n)
            self.declare_parameter(n, v)
        P("traj", "circle")            # circle | eight
        P("anchor", "odom")            # odom : (x0,y0,phi0) dans le repere odom ; robot : pose initiale du robot
        P("x0", 0.3); P("y0", 0.0); P("phi0_deg", 90.0)
        # DEPART DECALE (essai de convergence) : avec anchor:=robot, le DEBUT de la trajectoire est decale de (start_dx, start_dy)
        # par rapport au robot, dans le repere du robot (x devant, y a GAUCHE), et de start_dphi_deg en cap. Le robot demarre donc
        # a cet ecart de sa trajectoire et doit la rejoindre (pas de phase d'approche : mode article force). 0 = comportement habituel.
        P("start_dx", 0.0); P("start_dy", 0.0); P("start_dphi_deg", 0.0)
        P("radius", 0.5); P("v_ref", 0.15)          # cercle
        P("a", 0.7); P("W", 0.2)                    # huit
        P("mode", "hybrid")            # hybrid | article
        P("kx", 1.7); P("ky", 1.7); P("kphi", 1.5)
        P("vmax", 0.22); P("wmax", 2.84)
        P("v_roue_max", 0.20)          # vitesse max par roue (m/s) ; 0.0 = desactive
        P("wheel_sep", 0.160)          # ecartement des roues du Burger (m)
        P("quant_mode", "none")        # none | round | sd : compense la troncature au centieme du robot
        P("inner_loop", "none")        # none | ff | fntsm | dob | fntsm_dob (inner_loop.py)
        P("dob_tau", 0.3)              # s : constante de temps du filtre Q de l'observateur (variantes *dob)
        P("dob_hold", 0.5)             # s : delai apres l'engagement avant d'appliquer l'observateur
        P("k1", 5.0); P("k2", 1.0)     # gains de la boucle interne, axe angulaire
        P("k1v", 5.0); P("k2v", 1.0)   # gains de la boucle interne, axe lineaire
        P("corr_tau", 0.0)             # s : filtre passe-bas sur la correction (0 = aucun ; essai conseille 0.2)
        P("dvd_tau", 0.15)             # s : filtre de la derivee de la consigne (essai conseille 0.3)
        # perturbations injectees sur la commande envoyee (fenetre [pert_t0, pert_t1) de temps de suivi)
        P("pert_t0", 10.0); P("pert_t1", 25.0)
        P("pert_w_bias", 0.0); P("pert_v_bias", 0.0)      # rad/s, m/s (limites a +/-1.0 et +/-0.05 ; une valeur au-dela est ramenee a la limite, avec un avertissement)
        P("pert_w_gain", 1.0); P("pert_v_gain", 1.0)      # facteurs (limites a 0.5 ... 1.5)
        # RAFALES : pert_period > 0 -> la perturbation agit pendant pert_on secondes a t0, t0 + period, t0 + 2 period, ...
        # (tant que t < pert_t1) au lieu d'une seule fenetre continue. 0 = fenetre unique (comportement historique).
        P("pert_period", 0.0); P("pert_on", 0.0)           # s
        # pert_cue:=true : l'horaire (pert_t0, pert_t1, pert_period, pert_on) est seulement SIGNALE (terminal, RViz) ;
        # rien n'est applique a la commande. Pour une perturbation PHYSIQUE faite a la main (souffleur, poussee).
        P("pert_cue", False)
        P("log_extra", False)          # ajoute vd, wd, v_meas, w_meas, v_sent, w_sent au log
        P("viz", False)                # True : publie la trajectoire et l'etat (topics /tracking/config et /tracking/state) pour live_view.py
        P("wait_go", False)            # True : attend un message sur /tracking/go (std_msgs/Empty) avant de partir (depart synchronise)
        P("odom_timeout", 1.0)         # s : arret de securite si /odom ne change plus pendant ce temps en phase TRACK (0 = desactive)
        P("rate", 50.0)
        P("cmd_type", "auto")          # auto | twist | stamped
        P("duration", 60.0)            # duree de suivi apres engagement (s)
        P("log_path", "tracking_log.csv")
        g = lambda n: self.get_parameter(n).value
        self.g = g
        self.pub = None
        self.stamped = None
        self.t_wait = 0.0
        self.n_pub = 0
        self.warned_nosub = False
        self.sub_ok = False                            # le robot (abonne a /cmd_vel) est-il decouvert ?
        self.t_sub0 = None
        self.t_sub_ok = None
        self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.pose = None
        self.tracker = None
        self.t_last = None
        self.pose_build = None
        self.done = False
        self.aborted = False           # True : arret de securite (/odom fige) -> code de sortie 3
        self.odom_sig = None           # (x, y, v, w) du dernier /odom : sert a detecter un flux fige
        self.t_change = None           # instant du dernier /odom dont le contenu a change
        self.n_stop = 0                # nombre de zeros publies apres la fin
        self.finished = False          # True -> la boucle principale quitte
        self.quant = CmdQuantizer(g("quant_mode"))
        if g("inner_loop") not in ("none", "ff", "fntsm", "dob", "fntsm_dob"):
            raise ValueError("inner_loop doit valoir none, ff, fntsm, dob ou fntsm_dob")
        il = g("inner_loop")
        self.use_dob = "dob" in il
        self.inner = (InnerLoop(k1v=g("k1v"), k2v=g("k2v"), k1w=g("k1"), k2w=g("k2"), ts=1.0 / g("rate"),
                               dvd_tau=g("dvd_tau"), corr_tau=g("corr_tau"), sliding=("fntsm" in il),
                               dob_tau=(g("dob_tau") if self.use_dob else 0.0), dob_hold=g("dob_hold"))
                      if il != "none" else None)
        self.inner_on = False
        self.mav, self.maw = MovingAverage3(1.0), MovingAverage3(4.0)   # filtre la vitesse /odom (pics rejetes)
        self.vm = self.wm = 0.0
        clamp = lambda x, lo, hi: max(lo, min(hi, x))
        pw, pv = clamp(g("pert_w_bias"), -1.0, 1.0), clamp(g("pert_v_bias"), -0.05, 0.05)
        gw, gv = clamp(g("pert_w_gain"), 0.5, 1.5), clamp(g("pert_v_gain"), 0.5, 1.5)
        for nom, brut, borne in (("pert_w_bias", g("pert_w_bias"), pw), ("pert_v_bias", g("pert_v_bias"), pv),
                                 ("pert_w_gain", g("pert_w_gain"), gw), ("pert_v_gain", g("pert_v_gain"), gv)):
            if brut != borne:                                            # jamais en silence : la valeur appliquee n'est pas celle demandee
                self.get_logger().warn(f"{nom} = {brut} hors des limites : ramene a {borne}")
        per, on = float(g("pert_period")), float(g("pert_on"))
        if per < 0.0 or on < 0.0:
            raise ValueError("pert_period et pert_on doivent etre >= 0")
        if per > 0.0 and on <= 0.0:
            raise ValueError("pert_on doit etre > 0 quand pert_period > 0 (duree de chaque rafale, en s)")
        on = min(on, per) if per > 0.0 else 0.0
        self.cue = bool(g("pert_cue"))
        self.horaire = (g("pert_t0"), g("pert_t1"), per, on)             # horaire de la perturbation (appliquee ou signalee)
        if self.cue:
            pv = pw = 0.0
            gv = gw = 1.0                                                # rien n'est applique a la commande
        self.pert = Perturbation(g("pert_t0"), g("pert_t1"), pv, pw, gv, gw, per, on)
        self.cue_n, self.cue_prec = 0, False                             # compteur de rafales signalees (mode cue)
        nraf = len(debuts_rafales(g("pert_t0"), g("pert_t1"), per, g("duration")))
        rafales = (f", en {nraf} rafale(s) de {on} s toutes les {per} s" if per > 0.0 else "")
        if self.cue:
            self.get_logger().warn(f"MODE REPERE : horaire de perturbation signale seulement, RIEN n'est applique a la commande "
                                   f"([{g('pert_t0')}, {g('pert_t1')}) s de suivi{rafales})")
        elif self.pert.active:
            self.get_logger().warn(f"PERTURBATION ACTIVE sur [{g('pert_t0')}, {g('pert_t1')}) s de suivi{rafales} : "
                                   f"v_bias={pv} w_bias={pw} v_gain={gv} w_gain={gw}")
        self.extra = self.inner is not None or self.pert.active or bool(g("log_extra"))
        self.logf = open(g("log_path"), "w", newline="")
        self.log = csv.writer(self.logf)
        head = ["t", "state", "x", "y", "phi", "xr", "yr", "phir", "xe", "ye", "phie", "v_cmd", "w_cmd"]
        if self.extra:
            head += ["vd", "wd", "v_meas", "w_meas", "v_sent", "w_sent"]
            if self.use_dob:
                head += ["dh_v", "dh_w"]                   # perturbation estimee par l'observateur
        self.log.writerow(head)
        self.viz = bool(g("viz"))
        self.pub_cfg = self.pub_state = None
        if self.viz:                       # visualisation (live_view.py) : n'agit pas sur la commande ni sur le log
            from std_msgs.msg import String
            from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
            self._String = String
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.pub_cfg = self.create_publisher(String, "/tracking/config", qos)    # une fois, memorise pour les abonnes tardifs
            self.pub_state = self.create_publisher(String, "/tracking/state", 10)    # a chaque pas de commande
        self.wait_go = bool(g("wait_go"))
        self.go = not self.wait_go
        self.t_msg_go = 0.0
        if self.wait_go:
            from std_msgs.msg import Empty
            self.sub_go = self.create_subscription(Empty, "/tracking/go", self.on_go, 10)
        self.timer = self.create_timer(1.0 / g("rate"), self.on_timer)
        self.get_logger().info("tracking_node pret : attend /odom")

    def on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        tw = m.twist.twist
        self.vm, self.wm = self.mav(tw.linear.x), self.maw(tw.angular.z)
        sig = (p.position.x, p.position.y, tw.linear.x, tw.angular.z)
        if sig != self.odom_sig:                       # contenu identique = flux fige (ou plus de message du tout)
            self.odom_sig, self.t_change = sig, self.now()

    def on_go(self, _msg):
        if not self.go:
            self.go = True
            self.get_logger().info("signal de depart recu (/tracking/go) : le suivi commence")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def build(self):
        g = self.g
        if g("anchor") == "robot":
            x0, y0, ph0 = self.pose
        else:
            x0, y0, ph0 = g("x0"), g("y0"), math.radians(g("phi0_deg"))
        mode = g("mode")
        dx0, dy0, dph0 = g("start_dx"), g("start_dy"), g("start_dphi_deg")
        if dx0 or dy0 or dph0:
            if g("anchor") != "robot":
                self.get_logger().warn("start_dx / start_dy / start_dphi_deg ignores : ils ne valent qu'avec anchor:=robot")
            else:
                lim = (("start_dx", dx0, 0.40), ("start_dy", dy0, 0.40), ("start_dphi_deg", dph0, 45.0))
                vals = []
                for nom, val, mx in lim:
                    c = max(-mx, min(mx, val))
                    if c != val:
                        self.get_logger().warn(f"{nom} = {val} ramene a {c} (limite de securite +/-{mx})")
                    vals.append(c)
                dx0, dy0, dph0 = vals
                if mode != "article":
                    self.get_logger().warn("depart decale : mode article force (la phase d'approche du mode hybrid "
                                           "ramenerait le robot sur le depart et effacerait l'ecart)")
                    mode = "article"
                x0, y0, ph0 = (x0 + math.cos(ph0) * dx0 - math.sin(ph0) * dy0,
                               y0 + math.sin(ph0) * dx0 + math.cos(ph0) * dy0,
                               ph0 + math.radians(dph0))
                self.get_logger().info(f"DEPART DECALE : debut de trajectoire a {dx0 * 100:+.1f} cm devant, "
                                       f"{dy0 * 100:+.1f} cm a gauche, {dph0:+.1f} deg de cap par rapport au robot")
        self.mode_eff = mode
        self.pose_build = self.pose if (dx0 or dy0 or dph0) and g("anchor") == "robot" else None   # pour verifier que le robot n'a pas bouge avant le depart
        traj = (Circle(x0, y0, ph0, g("radius"), g("v_ref")) if g("traj") == "circle"
                else Eight(x0, y0, ph0, g("a"), g("W")))
        self.tracker = Tracker(traj, mode=mode, kx=g("kx"), ky=g("ky"), kphi=g("kphi"),
                               vmax=g("vmax"), wmax=g("wmax"),
                               v_roue_max=g("v_roue_max"), L=g("wheel_sep"))
        self.get_logger().info(f"trajectoire {g('traj')} ancree en ({x0:.2f}, {y0:.2f}, "
                               f"{math.degrees(ph0):.0f} deg), mode {mode}, "
                               f"saturation roues {g('v_roue_max'):.2f} m/s, quant_mode {g('quant_mode')}, boucle interne {g('inner_loop')}"
                               + (f" (corr_tau {g('corr_tau')}, dvd_tau {g('dvd_tau')}"
                                  + (f", dob_tau {g('dob_tau')}" if self.use_dob else "") + ")"
                                  if g('inner_loop') != 'none' else ""))
        if self.pose_build is not None:                # depart decale : ou est le robot par rapport a la trajectoire ?
            per = (2.0 * math.pi * traj.R / traj.v_ref) if isinstance(traj, Circle) else (2.0 * math.pi / traj.W)
            dans, dist = position_vs_trajectoire([traj.ref(per * i / 720)[:2] for i in range(720)], self.pose[:2])
            if dist < 0.02:
                self.get_logger().warn(f"depart decale : le robot est SUR la trajectoire (a {dist * 100:.1f} cm d'une de ses branches) : "
                                       "ce n'est pas un depart eloigne ; augmenter l'ecart (start_dx / start_dy)")
            else:
                self.get_logger().info(f"depart decale : le robot est {'DANS' if dans else 'HORS de'} la surface delimitee par la trajectoire, "
                                       f"a {dist * 100:.1f} cm de la trajectoire (point le plus proche)")
        if self.viz:
            self.publish_config()

    def perturbe_a(self, t):
        """True si la perturbation (appliquee, ou seulement signalee avec pert_cue) agit au temps de suivi t."""
        if self.cue:
            return fenetre_active(t, *self.horaire)
        return self.pert.en_cours(t)

    def publish_config(self):
        """Trajectoire complete (une periode), parametres et fenetre de perturbation, pour le visualiseur."""
        g, traj = self.g, self.tracker.traj
        per = (2.0 * math.pi * traj.R / traj.v_ref) if isinstance(traj, Circle) else (2.0 * math.pi / traj.W)
        n = 360
        pts = [traj.ref(per * i / n) for i in range(n)]
        pr = {k: g(k) for k in self._pnames if k not in ("viz", "log_path")}
        pr["mode"] = getattr(self, "mode_eff", pr.get("mode"))
        cfg = {"params": pr, "pose0": list(self.pose), "start": list(traj.start), "periode": per,
               "duree": g("duration"), "path": [[round(p[0], 4), round(p[1], 4)] for p in pts],
               "pert": {"actif": bool(self.pert.active or self.cue), "t0": self.pert.t0, "t1": self.pert.t1,
                        "v_bias": self.pert.v_bias, "w_bias": self.pert.w_bias,
                        "v_gain": self.pert.v_gain, "w_gain": self.pert.w_gain,
                        "period": self.pert.period, "on": self.pert.on, "cue": self.cue}}
        m = self._String()
        m.data = json.dumps(cfg)
        self.pub_cfg.publish(m)

    def ensure_publisher(self):
        """Cree le publieur avec le bon type. Retourne False tant que ce n'est pas possible."""
        if self.pub is not None:
            return True
        mode = self.g("cmd_type")
        if mode == "auto":
            infos = self.get_subscriptions_info_by_topic("/cmd_vel")
            types = [i.topic_type for i in infos]
            if any(t.endswith("TwistStamped") for t in types):
                mode = "stamped"
            elif any(t.endswith("/Twist") for t in types):
                mode = "twist"
            else:
                now = self.now()
                if now - self.t_wait > 2.0:
                    self.t_wait = now
                    self.get_logger().warn("aucun abonne sur /cmd_vel : Gazebo est-il lance ? "
                                           "(ou forcer -p cmd_type:=twist / stamped)")
                return False
        self.stamped = (mode == "stamped")
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, "/cmd_vel", 10)
        self.get_logger().info("publication sur /cmd_vel en " + ("TwistStamped" if self.stamped else "Twist"))
        return True

    def send(self, v, w):
        if self.pub is None:
            return
        self.n_pub += 1
        if self.n_pub == 150 and self.pub.get_subscription_count() == 0 and not self.warned_nosub:
            self.warned_nosub = True
            self.get_logger().warn("/cmd_vel n'a aucun abonne : type incompatible ? "
                                   "essayer -p cmd_type:=twist ou -p cmd_type:=stamped")
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        else:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def on_timer(self):
        if self.pose is None or not self.ensure_publisher():
            return
        if self.tracker is None:
            self.build()
        if not self.sub_ok:                            # ne pas demarrer tant que le robot n'a pas ete decouvert (DDS) : sinon les premieres commandes se perdent
            tn = self.now()
            if self.t_sub0 is None:
                self.t_sub0 = tn
            n_sub = self.pub.get_subscription_count()
            if n_sub >= 1 and self.t_sub_ok is None:
                self.t_sub_ok = tn
                self.get_logger().info(f"/cmd_vel : abonne detecte apres {tn - self.t_sub0:.2f} s")
            if self.t_sub_ok is not None and tn - self.t_sub_ok >= 0.5:
                self.sub_ok = True
            elif tn - self.t_sub0 > 5.0:
                self.sub_ok = True
                self.get_logger().warn("/cmd_vel : aucun abonne apres 5 s, demarrage quand meme (voir l'avertissement sur le type de message)")
            else:
                return
        if not self.go:                                # depart synchronise : aucune commande tant que /tracking/go n'est pas recu
            tn = self.now()
            if tn - self.t_msg_go > 5.0:
                self.t_msg_go = tn
                self.get_logger().info("en attente du signal de depart sur /tracking/go (le robot reste immobile)")
            return
        t = self.now()
        if self.t_last is None:
            self.t_last = t
            if self.pose_build is not None:                # depart decale : la trajectoire est ancree sur la pose du lancement du noeud
                b, p = self.pose_build, self.pose
                dpos, dang = math.hypot(p[0] - b[0], p[1] - b[1]), abs(math.degrees(math.atan2(math.sin(p[2] - b[2]), math.cos(p[2] - b[2]))))
                if dpos > 0.01 or dang > 2.0:
                    self.get_logger().warn(f"ATTENTION : le robot a bouge depuis le lancement du noeud ({dpos * 100:.1f} cm, {dang:.1f} deg) : "
                                           "l'ecart de depart n'est plus celui demande. Arretez (Ctrl+C) et relancez le noeud avec le robot immobile.")
            return
        dt, self.t_last = t - self.t_last, t
        if dt <= 0.0:
            return
        if self.done:
            # zeros pendant ~1 s pour etre sur que le robot les recoit, puis sortie
            self.send(0.0, 0.0)
            self.n_stop += 1
            if self.n_stop >= int(self.g("rate")):
                self.finished = True
            return
        tmo = self.g("odom_timeout")
        if tmo > 0 and self.tracker.state == "TRACK" and t - self.t_change > tmo:
            # /odom ne change plus (aucun message, ou messages identiques) : le controleur ne voit plus le robot.
            # Observe le 13/11 (biais_w__sans__02) : 28 s de pilotage a l'aveugle, commandes croissantes. On arrete.
            self.aborted = self.done = True
            self.logf.flush()
            self.get_logger().error(f"ARRET DE SECURITE : /odom fige depuis {t - self.t_change:.1f} s "
                                    f"(suivi a t = {self.tracker.s:.1f} s). Robot arrete, log conserve : "
                                    + self.g("log_path"))
            self.send(0.0, 0.0)
            return
        v, w, info = self.tracker.step(self.pose, dt)
        vd, wd = v, w                       # consignes de la boucle externe (Kanayama)
        trk = info["state"] == "TRACK"
        if self.inner is not None and trk:
            if not self.inner_on:
                self.inner.reset(self.vm, self.wm)
                self.inner_on = True
            v, w = self.tracker._sat(*self.inner.step(vd, wd, self.vm, self.wm, dt))
            self.inner.note_sent(v, w)          # commande reellement emise (avant perturbation) : modele de l'observateur
        elif not trk:
            self.inner_on = False
        vs, ws = self.pert(v, w, self.tracker.s) if trk else (v, w)     # perturbation (si active)
        if self.cue and trk:                                            # mode repere : on SIGNALE chaque rafale, on n'applique rien
            on_now = self.perturbe_a(self.tracker.s)
            if on_now and not self.cue_prec:
                self.cue_n += 1
                self.get_logger().warn(f"SOUFFLER : rafale {self.cue_n} (t = {self.tracker.s:.1f} s de suivi)")
            elif self.cue_prec and not on_now:
                self.get_logger().info("fin de la rafale")
            self.cue_prec = on_now
        vs, ws = self.tracker._sat(vs, ws)
        vs, ws = self.quant(vs, ws)         # commande ENVOYEE ; le log garde la commande demandee (v, w)
        self.send(vs, ws)
        x, y, ph = self.pose
        self.log.writerow([f"{t:.3f}", info["state"], f"{x:.4f}", f"{y:.4f}", f"{ph:.4f}",
                           f"{info.get('xr', float('nan')):.4f}", f"{info.get('yr', float('nan')):.4f}",
                           f"{info.get('phir', float('nan')):.4f}",
                           f"{info.get('xe', float('nan')):.4f}", f"{info.get('ye', float('nan')):.4f}",
                           f"{info.get('phie', float('nan')):.4f}", f"{v:.4f}", f"{w:.4f}"]
                          + ([f"{vd:.4f}", f"{wd:.4f}", f"{self.vm:.4f}", f"{self.wm:.4f}",
                              f"{vs:.4f}", f"{ws:.4f}"] if self.extra else [])
                          + ([f"{self.inner.d_hat[0]:.4f}", f"{self.inner.d_hat[1]:.4f}"] if self.use_dob else []))
        tr = self.tracker
        if self.viz:
            nn = lambda k: info.get(k)                     # absent hors TRACK -> null
            m = self._String()
            m.data = json.dumps({"ts": round(tr.s - dt, 3) if trk else -1.0, "st": info["state"],
                                 "x": x, "y": y, "phi": ph, "xr": nn("xr"), "yr": nn("yr"),
                                 "xe": nn("xe"), "ye": nn("ye"), "v": v, "w": w,
                                 "pert": bool(trk and self.perturbe_a(tr.s)),
                                 # perturbation RESSENTIE : estimation de l'observateur [dh_v (m/s), dh_w (rad/s)] ; null sans observateur
                                 "dh": ([round(float(self.inner.d_hat[0]), 4), round(float(self.inner.d_hat[1]), 4)]
                                        if (self.use_dob and trk) else None)})
            self.pub_state.publish(m)
        if tr.t_engage is not None and tr.state == "TRACK" and tr.s >= self.g("duration"):
            self.done = True
            self.logf.flush()
            self.get_logger().info("duree atteinte : robot arrete, log ecrit dans " + self.g("log_path"))

    def stop(self):
        """Publie plusieurs zeros (le contexte ROS est encore valide ici), puis ferme le log."""
        for _ in range(10):
            try:
                self.send(0.0, 0.0)
            except Exception:
                break
            time.sleep(0.05)
        try:
            self.logf.close()
        except Exception:
            pass


def main(args=None):
    # Pas de gestionnaire Ctrl+C de rclpy : sinon il ferme le contexte AVANT
    # qu'on ait pu publier la vitesse nulle.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TrackingNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C : arret du robot")
    finally:
        node.stop()
        node.get_logger().info("noeud termine, vitesse nulle envoyee")
        node.destroy_node()
        rclpy.try_shutdown()
    if node.aborted:
        sys.exit(3)                    # code 3 : arret de securite (run_campagne.sh classe l'essai en incident)


if __name__ == "__main__":
    main()
