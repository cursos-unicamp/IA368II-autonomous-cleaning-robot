"""Lleva a SAM por una ruta de puntos guiándose con la pose real (/sam/odom_groundtruth).

Como route_driver de pepper_multilaser_slam (Fase 1): sirve para recorrer la casa mientras el SLAM
hace el mapa, sin depender del propio SLAM. La ruta sale de config/house.yaml (`routes.<nombre>`,
frame world de CoppeliaSim).

    ros2 run sam_coppelia route_driver --ros-args -p route:=mapping

Base diferencial: gira en el sitio si el error de rumbo es grande; si no, avanza corrigiendo el rumbo.
Se detiene si el láser ve algo a menos de `stop_dist` delante (persona que cruza) y espera.
Al terminar publica True en /sam/route_done y sale.
"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RouteDriver(Node):
    def __init__(self):
        super().__init__("route_driver")
        default_cfg = os.path.join(get_package_share_directory("sam_coppelia"), "config", "house.yaml")
        cfg_file = self.declare_parameter("config", default_cfg).value
        name = self.declare_parameter("route", "mapping").value
        self.v_max = self.declare_parameter("v_max", 0.3).value
        self.w_max = self.declare_parameter("w_max", 0.8).value
        self.tol = self.declare_parameter("tolerance", 0.15).value
        self.stop_dist = self.declare_parameter("stop_dist", 0.35).value
        self.timeout = self.declare_parameter("timeout", 1200.0).value  # s de simulación
        cfg = yaml.safe_load(open(cfg_file, encoding="utf-8"))
        self.route = [tuple(p) for p in cfg["routes"][name]]
        self.i = 0
        self.pose = None
        self.front = math.inf
        self.t0 = None
        self.blocked_since = None
        self.pub = self.create_publisher(Twist, "/sam/cmd_vel", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.done_pub = self.create_publisher(Bool, "/sam/route_done", latched)
        self.create_subscription(Odometry, "/sam/odom_groundtruth", self.on_gt, 10)
        self.create_subscription(LaserScan, "/sam/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.step)
        self.finished = False
        self.get_logger().info(f"ruta '{name}': {len(self.route)} puntos")

    @staticmethod
    def _d(a, b):
        return (b[0] - a[0], b[1] - a[1])

    def on_gt(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = self.now

    def on_scan(self, s):
        best = math.inf
        for k, r in enumerate(s.ranges):
            a = s.angle_min + k * s.angle_increment
            if abs(a) < 0.45 and s.range_min <= r < best:  # cono de ±26° delante
                best = r
        self.front = best

    def step(self):
        if self.finished or self.pose is None:
            return
        x, y, th = self.pose
        if self.i >= len(self.route) or self.now - self.t0 > self.timeout:
            ok = self.i >= len(self.route)
            self.pub.publish(Twist())
            self.get_logger().info(f"ruta {'terminada' if ok else 'ABORTADA por timeout'} en {self.now - self.t0:.0f} s")
            self.done_pub.publish(Bool(data=ok))
            self.finished = True
            return
        gx, gy = self.route[self.i]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < self.tol:
            self.get_logger().info(f"punto {self.i}/{len(self.route) - 1} ({gx:.2f}, {gy:.2f})")
            self.i += 1
            return
        err = wrap(math.atan2(dy, dx) - th)
        cmd = Twist()
        cmd.angular.z = max(-self.w_max, min(self.w_max, 1.5 * err))
        if abs(err) < 0.35:
            v = min(self.v_max, 0.6 * dist) * math.cos(err)
            if self.front < self.stop_dist:
                v = 0.0
                if self.blocked_since is None:
                    self.blocked_since = self.now
                    self.get_logger().info(f"obstáculo a {self.front:.2f} m: espero")
            else:
                self.blocked_since = None
            cmd.linear.x = v
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = RouteDriver()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
