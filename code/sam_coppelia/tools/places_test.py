#!/usr/bin/env python3
"""Prueba de los lugares: manda a SAM a cada lugar con /pepper/go_to y mide la llegada.

    python3 sam_coppelia/tools/places_test.py results/coppelia/nav/lugares_r1 [lugar1 lugar2 ...]

Necesita nav.launch.py en marcha (Nav2 + place_navigator). Por cada orden espera
/pepper/place_status (arrived | failed) y compara la pose real (/sam/odom_groundtruth, frame world =
map) con la pose del lugar (config/places.yaml): error de posición y de orientación, y tiempo
simulado. También cuenta el acercamiento mínimo del láser (persona o mueble) durante el trayecto.
Escribe places.jsonl y summary.md.
"""
import json
import math
import os
import sys
import time

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT = ["cocina", "sala", "dormitorio", "comedor", "bano", "entrada", "barra", "distribuidor",
           "pasillo", "inicio"]


class Tester(Node):
    def __init__(self):
        super().__init__("places_test", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(String, "/pepper/go_to", 10)
        self.status = None
        self.gt = None
        self.min_scan = math.inf
        self.create_subscription(String, "/pepper/place_status", self.on_status, 10)
        self.create_subscription(Odometry, "/sam/odom_groundtruth", self.on_gt, 10)
        self.create_subscription(LaserScan, "/sam/scan", self.on_scan, qos_profile_sensor_data)

    def on_status(self, m):
        self.status = json.loads(m.data)

    def on_gt(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.gt = (m.pose.pose.position.x, m.pose.pose.position.y, yaw,
                   m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def on_scan(self, s):
        r = [x for x in s.ranges if s.range_min <= x < math.inf]
        if r:
            self.min_scan = min(self.min_scan, min(r))

    def spin_until(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end and not cond():
            rclpy.spin_once(self, timeout_sec=0.1)
        return cond()


def main():
    out = sys.argv[1]
    names = sys.argv[2:] or DEFAULT
    os.makedirs(out, exist_ok=True)
    places = yaml.safe_load(open(os.path.join(PKG, "config", "places.yaml"), encoding="utf-8"))["places"]
    rclpy.init()
    n = Tester()
    n.spin_until(lambda: n.gt is not None and n.pub.get_subscription_count() > 0, 30)
    rows = []
    with open(os.path.join(out, "places.jsonl"), "w") as f:
        for name in names:
            n.status, n.min_scan = None, math.inf
            t0 = n.gt[3]
            n.pub.publish(String(data=name))
            n.spin_until(lambda: n.status is not None and n.status["phase"] in ("arrived", "failed", "unknown"), 600)
            ph = n.status["phase"] if n.status else "timeout"
            n.spin_until(lambda: False, 1.0)
            x, y, yaw, t1 = n.gt
            px, py, pyaw = places[name]["pose"]
            row = {"place": name, "result": ph, "t_s": round(t1 - t0, 1),
                   "pos_err_m": round(math.hypot(x - px, y - py), 3),
                   "yaw_err_deg": round(math.degrees(math.remainder(yaw - math.radians(pyaw), math.tau)), 1),
                   "min_scan_m": round(n.min_scan, 3), "gt": [round(x, 3), round(y, 3), round(math.degrees(yaw), 1)]}
            rows.append(row)
            f.write(json.dumps(row) + "\n")
            f.flush()
            print(row, flush=True)
    ok = [r for r in rows if r["result"] == "arrived"]
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write(f"# Lugares: {len(ok)}/{len(rows)} alcanzados\n\n| lugar | resultado | tiempo [s] | error pos. [m] | "
                "error yaw [°] | láser mín. [m] |\n|---|---|---|---|---|---|\n")
        for r in rows:
            f.write(f"| {r['place']} | {r['result']} | {r['t_s']} | {r['pos_err_m']} | {r['yaw_err_deg']} | {r['min_scan_m']} |\n")
        if ok:
            f.write(f"\nMedia de los alcanzados: error {sum(r['pos_err_m'] for r in ok) / len(ok):.3f} m, "
                    f"{sum(abs(r['yaw_err_deg']) for r in ok) / len(ok):.1f}°, {sum(r['t_s'] for r in ok) / len(ok):.0f} s\n")
    print(open(os.path.join(out, "summary.md")).read())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
