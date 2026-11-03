#!/usr/bin/env python3
"""
tracking_node.py - noeud ROS 2 : suivi de trajectoire (Kanayama + approche) pour TurtleBot3.

Lit /odom, publie /cmd_vel. Le type du message depend de l'installation :
  - Humble + Gazebo Classic : geometry_msgs/Twist
  - Jazzy  + Gazebo Harmonic : geometry_msgs/TwistStamped
Par defaut (cmd_type:=auto) le noeud lit le type attendu par l'abonne de /cmd_vel.
La boucle interne robuste n'est PAS encore dans ce noeud : v_cmd = vd.

Lancement (Gazebo deja lance, avec use_sim_time) :
    cd ~/ros2_ws/src/tb3_fntsm/scripts
    python3 tracking_node.py --ros-args -p use_sim_time:=true \
        -p traj:=circle -p x0:=0.3 -p y0:=0.0 -p phi0_deg:=90.0 -p mode:=hybrid
"""
import csv
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped
from tracking_core import Circle, Eight, Tracker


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
        self.logf = open(g("log_path"), "w", newline="")
        self.log = csv.writer(self.logf)
        self.log.writerow(["t", "state", "x", "y", "phi", "xr", "yr", "phir",
                           "xe", "ye", "phie", "v_cmd", "w_cmd"])
        self.timer = self.create_timer(1.0 / g("rate"), self.on_timer)
        self.get_logger().info("tracking_node pret : attend /odom")

    def on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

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
                               vmax=g("vmax"), wmax=g("wmax"))
        self.get_logger().info(f"trajectoire {g('traj')} ancree en ({x0:.2f}, {y0:.2f}, "
                               f"{math.degrees(ph0):.0f} deg), mode {g('mode')}")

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
            self.send(0.0, 0.0)
            return
        v, w, info = self.tracker.step(self.pose, dt)
        self.send(v, w)
        x, y, ph = self.pose
        self.log.writerow([f"{t:.3f}", info["state"], f"{x:.4f}", f"{y:.4f}", f"{ph:.4f}",
                           f"{info.get('xr', float('nan')):.4f}", f"{info.get('yr', float('nan')):.4f}",
                           f"{info.get('phir', float('nan')):.4f}",
                           f"{info.get('xe', float('nan')):.4f}", f"{info.get('ye', float('nan')):.4f}",
                           f"{info.get('phie', float('nan')):.4f}", f"{v:.4f}", f"{w:.4f}"])
        tr = self.tracker
        if tr.t_engage is not None and tr.state == "TRACK" and tr.s >= self.g("duration"):
            self.done = True
            self.logf.flush()
            self.get_logger().info("duree atteinte : robot arrete, log ecrit dans " + self.g("log_path"))

    def stop(self):
        try:
            self.send(0.0, 0.0)
            self.logf.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = TrackingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
