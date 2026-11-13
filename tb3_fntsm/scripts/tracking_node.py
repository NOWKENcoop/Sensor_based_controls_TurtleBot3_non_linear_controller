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
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped
from tracking_core import Circle, Eight, Tracker, CmdQuantizer, Perturbation
from inner_loop import InnerLoop, MovingAverage3


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TrackingNode(Node):
    def __init__(self):
        super().__init__("tracking_node")
        P = self.declare_parameter
        P("traj", "circle")            # circle | eight
        P("anchor", "odom")            # odom : (x0,y0,phi0) dans le repere odom ; robot : pose initiale du robot
        P("x0", 0.3); P("y0", 0.0); P("phi0_deg", 90.0)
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
        P("pert_w_bias", 0.0); P("pert_v_bias", 0.0)      # rad/s, m/s (limites a +/-0.3 et +/-0.05)
        P("pert_w_gain", 1.0); P("pert_v_gain", 1.0)      # facteurs (limites a 0.5 ... 1.5)
        P("log_extra", False)          # ajoute vd, wd, v_meas, w_meas, v_sent, w_sent au log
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
        self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.pose = None
        self.tracker = None
        self.t_last = None
        self.done = False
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
        pw, pv = clamp(g("pert_w_bias"), -0.3, 0.3), clamp(g("pert_v_bias"), -0.05, 0.05)
        gw, gv = clamp(g("pert_w_gain"), 0.5, 1.5), clamp(g("pert_v_gain"), 0.5, 1.5)
        self.pert = Perturbation(g("pert_t0"), g("pert_t1"), pv, pw, gv, gw)
        if self.pert.active:
            self.get_logger().warn(f"PERTURBATION ACTIVE sur [{g('pert_t0')}, {g('pert_t1')}) s de suivi : "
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
        self.timer = self.create_timer(1.0 / g("rate"), self.on_timer)
        self.get_logger().info("tracking_node pret : attend /odom")

    def on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        tw = m.twist.twist
        self.vm, self.wm = self.mav(tw.linear.x), self.maw(tw.angular.z)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def build(self):
        g = self.g
        if g("anchor") == "robot":
            x0, y0, ph0 = self.pose
        else:
            x0, y0, ph0 = g("x0"), g("y0"), math.radians(g("phi0_deg"))
        traj = (Circle(x0, y0, ph0, g("radius"), g("v_ref")) if g("traj") == "circle"
                else Eight(x0, y0, ph0, g("a"), g("W")))
        self.tracker = Tracker(traj, mode=g("mode"), kx=g("kx"), ky=g("ky"), kphi=g("kphi"),
                               vmax=g("vmax"), wmax=g("wmax"),
                               v_roue_max=g("v_roue_max"), L=g("wheel_sep"))
        self.get_logger().info(f"trajectoire {g('traj')} ancree en ({x0:.2f}, {y0:.2f}, "
                               f"{math.degrees(ph0):.0f} deg), mode {g('mode')}, "
                               f"saturation roues {g('v_roue_max'):.2f} m/s, quant_mode {g('quant_mode')}, boucle interne {g('inner_loop')}"
                               + (f" (corr_tau {g('corr_tau')}, dvd_tau {g('dvd_tau')}"
                                  + (f", dob_tau {g('dob_tau')}" if self.use_dob else "") + ")"
                                  if g('inner_loop') != 'none' else ""))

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
        t = self.now()
        if self.t_last is None:
            self.t_last = t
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


if __name__ == "__main__":
    main()
