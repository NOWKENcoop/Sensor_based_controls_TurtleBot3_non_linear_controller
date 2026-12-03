#!/usr/bin/env python3
"""
trace_rviz.py - publishes, for display in RViz:
  /robot_path : path actually followed by the robot (built from /odom)
  /ref_path   : reference trajectory, anchored on the first /odom pose (same as anchor:=robot)

Start it BEFORE tracking_node.py, robot standing still, with the SAME trajectory parameters:
    source ~/projet_fntsm/env.sh
    python3 trace_rviz.py --ros-args -p traj:=circle -p radius:=0.3 -p v_ref:=0.12
    python3 trace_rviz.py --ros-args -p traj:=eight -p a:=0.4 -p W:=0.2
Restart it before every trial (new anchor, empty robot path).
RViz: Fixed Frame = odom ; Add -> By topic -> /robot_path and /ref_path -> Path.
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from tracking_core import Circle, Eight   # same trajectory classes as tracking_node.py

MIN_STEP = 0.005  # minimum distance (m) between two stored robot poses
N_REF = 360       # number of points used to draw one lap of the reference


def yaw_from_quat(q):
    """Heading angle (rad) from a quaternion (same formula as tracking_node.py)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TraceRviz(Node):
    def __init__(self):
        super().__init__("trace_rviz")
        # Trajectory parameters: same names and meaning as in tracking_node.py
        P = self.declare_parameter
        P("traj", "circle")              # circle | eight
        P("radius", 0.3); P("v_ref", 0.12)   # circle (m, m/s)
        P("a", 0.4); P("W", 0.2)             # eight (m, rad/s)

        # Robot path, accumulated from /odom, expressed in the odom frame
        self.path = Path()
        self.path.header.frame_id = "odom"
        self.last_xy = None   # (x, y) of the last stored pose; None before the first message

        # Reference path, built once at the first /odom message
        self.ref_path = None

        self.pub_robot = self.create_publisher(Path, "/robot_path", 10)
        self.pub_ref = self.create_publisher(Path, "/ref_path", 10)
        self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        # Republish the reference every second so that RViz gets it even if opened late
        self.timer = self.create_timer(1.0, self.publish_ref)
        self.get_logger().info("trace_rviz ready: waiting for /odom")

    def build_ref(self, x0, y0, phi0):
        """Sample one lap of the reference trajectory anchored on (x0, y0, phi0)."""
        g = lambda name: self.get_parameter(name).value
        if g("traj") == "circle":
            traj = Circle(x0, y0, phi0, g("radius"), g("v_ref"))
            period = 2.0 * math.pi * g("radius") / g("v_ref")   # time for one lap (s)
        else:
            traj = Eight(x0, y0, phi0, g("a"), g("W"))
            period = 2.0 * math.pi / g("W")

        path = Path()
        path.header.frame_id = "odom"
        for k in range(N_REF + 1):                 # +1 to close the loop
            xr, yr, phir, _, _ = traj.ref(period * k / N_REF)
            p = PoseStamped()
            p.header.frame_id = "odom"
            p.pose.position.x = xr
            p.pose.position.y = yr
            # Heading phir -> quaternion of a rotation about the vertical axis
            p.pose.orientation.z = math.sin(phir / 2.0)
            p.pose.orientation.w = math.cos(phir / 2.0)
            path.poses.append(p)
        self.ref_path = path
        self.get_logger().info(f"reference '{g('traj')}' anchored at ({x0:.3f}, {y0:.3f}, "
                               f"{math.degrees(phi0):.0f} deg), one lap = {period:.1f} s")

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # First message: anchor the reference on the current robot pose
        if self.ref_path is None:
            self.build_ref(x, y, yaw_from_quat(msg.pose.pose.orientation))
            self.publish_ref()

        # Store the pose only if it is the first one or if the robot moved at least MIN_STEP
        moved = (self.last_xy is None
                 or math.hypot(x - self.last_xy[0], y - self.last_xy[1]) >= MIN_STEP)
        if moved:
            p = PoseStamped()
            p.header = msg.header
            p.pose = msg.pose.pose
            self.path.poses.append(p)
            self.last_xy = (x, y)

        # Publish at every /odom message so RViz shows the trace even if it was opened late
        self.path.header.stamp = msg.header.stamp
        self.pub_robot.publish(self.path)

    def publish_ref(self):
        if self.ref_path is None:
            return
        self.ref_path.header.stamp = self.get_clock().now().to_msg()
        self.pub_ref.publish(self.ref_path)


def main():
    rclpy.init()
    node = TraceRviz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
