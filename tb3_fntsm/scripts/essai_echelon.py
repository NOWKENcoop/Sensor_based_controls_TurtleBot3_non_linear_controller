#!/usr/bin/env python3
"""
essai_echelon.py - noeud ROS 2 d'identification : echelons de vitesse sur /cmd_vel,
reponse enregistree depuis /odom.

Sequence (duree totale = t_pre + 2*t_step + 2*t_rest, ~16 s par defaut) :
    pre   : 0                       (t_pre  = 2 s,  mesure du zero)
    lin   : v = v_step, w = 0       (t_step = 4 s)  -> avance en ligne droite
    rest1 : 0                       (t_rest = 3 s)  -> arret
    rot   : v = 0, w = w_step       (t_step = 4 s)  -> rotation sur place
    rest2 : 0                       (t_rest = 3 s)

Parametre seq (defaut "lin_rot") :
    seq:=lin_rot  -> sequence ci-dessus (ligne droite puis rotation sur place)
    seq:=combo    -> pre (2 s), combo (v_combo, w_combo pendant t_step s), rest3 (t_rest s)
                     = arc de cercle R = v_combo / w_combo (0.28 m par defaut), ~100 deg en 4 s
    seq:=all      -> lin_rot puis combo
Le robot avance d'environ v_step * (t_step + ~0.3) = 0.4 m : prevoir 1 m libre devant lui.
La rotation se fait sur place (w_step * t_step = 2 rad, environ 115 deg).

Securite : v_step est limite a 0.15 m/s, |w_step| a 1.0 rad/s. A la fin (ou sur Ctrl+C)
le noeud publie des vitesses nulles pendant ~1 s avant de se fermer, comme tracking_node.py.

Lancement (apres source ~/projet_fntsm/env.sh, bringup en route) :
    python3 essai_echelon.py --ros-args -p use_sim_time:=false -p log_path:=echelon_01.csv
Analyse :
    python3 analyse_echelon.py echelon_01.csv
"""
import csv
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped

V_LIM, W_LIM = 0.15, 1.0


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def schedule(t, v_step, w_step, t_pre, t_step, t_rest, seq="lin_rot", v_c=0.12, w_c=0.43):
    """(phase, v, w) a l'instant t depuis le depart ; None quand la sequence est finie."""
    segs = [("pre", 0.0, 0.0, t_pre)]
    if seq in ("lin_rot", "all"):
        segs += [("lin", v_step, 0.0, t_step), ("rest1", 0.0, 0.0, t_rest),
                 ("rot", 0.0, w_step, t_step), ("rest2", 0.0, 0.0, t_rest)]
    if seq in ("combo", "all"):
        segs += [("combo", v_c, w_c, t_step), ("rest3", 0.0, 0.0, t_rest)]
    acc = 0.0
    for name, v, w, d in segs:
        if t < acc + d:
            return name, v, w
        acc += d
    return None


class EchelonNode(Node):
    def __init__(self):
        super().__init__("essai_echelon")
        P = self.declare_parameter
        P("v_step", 0.10); P("w_step", 0.5)
        P("t_pre", 2.0); P("t_step", 4.0); P("t_rest", 3.0)
        P("seq", "lin_rot")                          # lin_rot | combo | all
        P("v_combo", 0.12); P("w_combo", 0.43)
        P("rate", 50.0)
        P("cmd_type", "twist")                       # twist | stamped
        P("log_path", "echelon.csv")
        g = lambda n: self.get_parameter(n).value
        self.g = g
        self.v_step = max(-V_LIM, min(V_LIM, float(g("v_step"))))
        self.w_step = max(-W_LIM, min(W_LIM, float(g("w_step"))))
        self.v_c = max(-V_LIM, min(V_LIM, float(g("v_combo"))))
        self.w_c = max(-W_LIM, min(W_LIM, float(g("w_combo"))))
        if g("seq") not in ("lin_rot", "combo", "all"):
            raise ValueError("seq doit valoir lin_rot, combo ou all")
        if self.v_step != g("v_step") or self.w_step != g("w_step") or \
                self.v_c != g("v_combo") or self.w_c != g("w_combo"):
            self.get_logger().warn(f"amplitudes limitees a v={self.v_step}, w={self.w_step}")
        self.stamped = (g("cmd_type") == "stamped")
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, "/cmd_vel", 10)
        self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.odom = None
        self.t0 = None
        self.phase = "pre"
        self.cmd = (0.0, 0.0)
        self.t_change = 0.0
        self.done = False
        self.n_stop = 0
        self.finished = False
        self.t_warn = 0.0
        self.logf = open(g("log_path"), "w", newline="")
        self.log = csv.writer(self.logf)
        self.log.writerow(["t", "phase", "v_cmd", "w_cmd", "t_change",
                           "x", "y", "phi", "v_odom", "w_odom"])
        self.timer = self.create_timer(1.0 / g("rate"), self.on_timer)
        self.get_logger().info(
            f"essai d'echelon pret (seq={g('seq')}) : v={self.v_step} m/s, w={self.w_step} rad/s, "
            f"combo v={self.v_c} + w={self.w_c} ({g('t_step')} s). Attend /odom et /cmd_vel.")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        p, tw = m.pose.pose, m.twist.twist
        self.odom = (p.position.x, p.position.y, yaw_from_quat(p.orientation),
                     tw.linear.x, tw.angular.z)
        if self.t0 is None:
            return
        t = self.now() - self.t0
        x, y, phi, v, w = self.odom
        self.log.writerow([f"{t:.4f}", self.phase, f"{self.cmd[0]:.4f}", f"{self.cmd[1]:.4f}",
                           f"{self.t_change:.4f}", f"{x:.5f}", f"{y:.5f}", f"{phi:.5f}",
                           f"{v:.5f}", f"{w:.5f}"])

    def send(self, v, w):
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
        if self.done:
            self.send(0.0, 0.0)
            self.n_stop += 1
            if self.n_stop >= int(self.g("rate")):
                self.finished = True
            return
        if self.t0 is None:
            if self.odom is None or self.pub.get_subscription_count() == 0:
                if self.now() - self.t_warn > 2.0:
                    self.t_warn = self.now()
                    self.get_logger().warn("attente de /odom et d'un abonne sur /cmd_vel "
                                           "(bringup lance ? bon ROS_DOMAIN_ID ?)")
                return
            self.t0 = self.now()
            self.get_logger().info("debut de la sequence")
        t = self.now() - self.t0
        s = schedule(t, self.v_step, self.w_step, self.g("t_pre"), self.g("t_step"),
                     self.g("t_rest"), self.g("seq"), self.v_c, self.w_c)
        if s is None:
            self.done = True
            self.logf.flush()
            self.get_logger().info("sequence terminee, log ecrit dans " + self.g("log_path"))
            return
        ph, v, w = s
        if (v, w) != self.cmd:
            self.t_change = t
            self.cmd = (v, w)
        self.phase = ph
        self.send(v, w)

    def stop(self):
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
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = EchelonNode()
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
