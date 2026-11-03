#!/usr/bin/env python3
"""
Test du code de tracking_node.py SANS ROS : on remplace rclpy et les messages par des
faux, on boucle noeud <-> plante simulee. Ne teste pas Gazebo ni le reseau ROS, seulement
la logique et la 'colle' du noeud (parametres, messages, log).   python3 smoke_test_node.py
"""
import math, sys, types, os, tempfile
from types import SimpleNamespace as NS

# ---------- faux rclpy / messages ----------
CLOCK = {"t": 0.0}
SUB_TYPE = {"t": "geometry_msgs/msg/TwistStamped"}
class _T:
    def __init__(s, t): s.nanoseconds = int(t * 1e9)
    def to_msg(s): return NS(sec=int(s.nanoseconds // 10**9), nanosec=int(s.nanoseconds % 10**9))
class _Clock:
    def now(s): return _T(CLOCK["t"])
class _Log:
    def info(s, m): print("[INFO]", m)
    warn = error = info
class _Pub:
    def __init__(s): s.last = None
    def publish(s, m): s.last = m
    def get_subscription_count(s): return 1
class FakeNode:
    def __init__(s, name): s._p = {}; s.pub = None; s.cb_sub = None; s.cb_timer = None
    def declare_parameter(s, n, d): s._p[n] = NS(value=d)
    def get_parameter(s, n): return s._p[n]
    def create_publisher(s, t, topic, q): s.pub = _Pub(); return s.pub
    def create_subscription(s, t, topic, cb, q): s.cb_sub = cb; return None
    def create_timer(s, per, cb): s.cb_timer = cb; return None
    def get_subscriptions_info_by_topic(s, topic):
        return [NS(topic_type=SUB_TYPE["t"])] if SUB_TYPE["t"] else []
    def get_clock(s): return _Clock()
    def get_logger(s): return _Log()
    def destroy_node(s): pass
class Msg:  # message generique avec attributs imbriques a la demande
    def __getattr__(s, k):
        if k.startswith("__"): raise AttributeError(k)
        o = Msg(); object.__setattr__(s, k, o); return o
mods = {"rclpy": types.ModuleType("rclpy"), "rclpy.node": types.ModuleType("rclpy.node"),
        "nav_msgs": types.ModuleType("nav_msgs"), "nav_msgs.msg": types.ModuleType("nav_msgs.msg"),
        "geometry_msgs": types.ModuleType("geometry_msgs"), "geometry_msgs.msg": types.ModuleType("geometry_msgs.msg")}
mods["rclpy.node"].Node = FakeNode
for n in ("Odometry", "Twist", "TwistStamped"):
    setattr(mods["nav_msgs.msg" if n == "Odometry" else "geometry_msgs.msg"], n, Msg)
sys.modules.update(mods)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tracking_node as tn

# ---------- boucle ----------
import csv

def run(sub_type, cmd_type="auto"):
    SUB_TYPE["t"] = sub_type
    CLOCK["t"] = 0.0
    log = os.path.join(tempfile.gettempdir(), "smoke_log.csv")
    node = tn.TrackingNode()
    for k, v in dict(x0=0.3, y0=0.0, phi0_deg=90.0, mode="hybrid", duration=20.0,
                     log_path=log, cmd_type=cmd_type).items():
        node._p[k].value = v
    node.logf.close(); node.logf = open(log, "w", newline=""); node.log = csv.writer(node.logf)
    node.log.writerow(["t","state","x","y","phi","xr","yr","phir","xe","ye","phie","v_cmd","w_cmd"])
    DT, TAU = 0.02, 0.1
    x = y = phi = v = w = 0.0
    for i in range(int(60 / DT)):
        CLOCK["t"] += DT
        m = Msg(); m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(phi / 2), math.cos(phi / 2)
        m.pose.pose.orientation.x = m.pose.pose.orientation.y = 0.0
        node.cb_sub(m)
        node.cb_timer()
        c = node.pub.last if node.pub else None
        if c is None:
            vc = wc = 0.0
        elif node.stamped:
            vc, wc = c.twist.linear.x, c.twist.angular.z
        else:
            vc, wc = c.linear.x, c.angular.z
        a = math.exp(-DT / TAU); v, w = a * v + (1 - a) * vc, a * w + (1 - a) * wc
        x += DT * v * math.cos(phi + 0.5 * DT * w); y += DT * v * math.sin(phi + 0.5 * DT * w); phi += DT * w
    node.stop()
    return node, log

for sub, exp_stamped in (("geometry_msgs/msg/TwistStamped", True), ("geometry_msgs/msg/Twist", False)):
    print("\n=== abonne attend :", sub, "===")
    node, log = run(sub)
    assert node.stamped == exp_stamped, "mauvais type detecte"
    assert node.done, "le noeud aurait du s'arreter apres 'duration'"
    rows = open(log).read().strip().splitlines()
    print("lignes de log :", len(rows) - 1, "| dernier etat :", rows[-1].split(",")[1])

print("\n=== aucun abonne : le noeud doit attendre sans publier ===")
SUB_TYPE["t"] = None
node = tn.TrackingNode(); CLOCK["t"] = 0.0
m = Msg(); m.pose.pose.position.x = m.pose.pose.position.y = 0.0
m.pose.pose.orientation.x = m.pose.pose.orientation.y = m.pose.pose.orientation.z = 0.0
m.pose.pose.orientation.w = 1.0
node.cb_sub(m)
for _ in range(300):
    CLOCK["t"] += 0.02; node.cb_timer()
assert node.pub is None, "le noeud ne doit pas creer de publieur sans abonne en mode auto"
print("OK : en attente d'un abonne")
print("\nSMOKE TEST OK")
