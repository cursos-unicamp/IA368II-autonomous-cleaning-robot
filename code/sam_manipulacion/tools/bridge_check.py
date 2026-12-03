#!/usr/bin/env python3
"""Prueba del puente: trayectorias a los brazos y manos de SAM, error real y continuidad de /pepper/joint_states.

    ros2 launch sam_manipulacion bridge.launch.py &
    python3 sam_manipulacion/tools/bridge_check.py --n 10 --out results/sam/bridge

Mide:
  - por meta: código de resultado y error final (|q_medida − q_objetivo|, de /pepper/joint_states);
  - continuidad: sellos consecutivos de /pepper/joint_states separados exactamente un paso de simulación
    (ningún estado perdido) y /clock monótono.
"""
import argparse
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ("ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw")
# rangos «seguros» (lejos del cuerpo) para posturas al azar; R = espejo de L
RANGE_L = {"ShoulderPitch": (-0.6, 1.5), "ShoulderRoll": (0.1, 0.9), "ElbowYaw": (-1.6, 1.6),
           "ElbowRoll": (-1.4, -0.1), "WristYaw": (-1.6, 1.6)}
FINGERS = ("Index", "Middle", "Ring", "Thumb")
HAND_POSES = {  # (abducción, proximal, distal) en rad, igual para los 4 dedos
    "abierta": (0.0, 0.0, 0.0), "cerrada": (0.0, 1.4, 1.3), "media": (0.0, 0.7, 0.7),
    "abduccion+": (0.3, 0.3, 0.3), "abduccion-": (-0.3, 0.3, 0.3)}


class Check(Node):
    def __init__(self):
        super().__init__("sam_bridge_check")
        self.js = {}
        self.stamps = []
        self.lock = threading.Lock()
        self.create_subscription(JointState, "/pepper/joint_states", self._js, 200)
        self.ac = {c: ActionClient(self, FollowJointTrajectory, f"/pepper/{c}_controller/follow_joint_trajectory")
                   for c in ("LeftArm", "RightArm", "LeftHand", "RightHand")}

    def _js(self, m):
        with self.lock:
            self.js = dict(zip(m.name, m.position))
            self.stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def send(self, ctrl, names, q, t=2.0):
        tr = JointTrajectory(joint_names=names)
        tr.points = [JointTrajectoryPoint(positions=[float(v) for v in q],
                                          time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9)))]
        g = FollowJointTrajectory.Goal(trajectory=tr)
        f = self.ac[ctrl].send_goal_async(g)
        while not f.done():
            time.sleep(0.01)
        h = f.result()
        if not h.accepted:
            return None, "rechazada"
        r = h.get_result_async()
        while not r.done():
            time.sleep(0.01)
        res = r.result().result
        time.sleep(0.2)  # un par de mensajes de joint_states después del final
        with self.lock:
            err = {n: self.js[n] - v for n, v in zip(names, q)}
        return res.error_code, res.error_string, err


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    rclpy.init()
    node = Check()
    from rclpy.executors import SingleThreadedExecutor
    exe = SingleThreadedExecutor()
    exe.add_node(node)
    spin = threading.Thread(target=exe.spin, daemon=True)
    spin.start()
    for c in node.ac.values():
        if not c.wait_for_server(timeout_sec=20):
            raise SystemExit("no está el puente")
    time.sleep(1.0)
    rng = np.random.default_rng(a.seed)
    rows = []
    for side, ctrl in (("L", "LeftArm"), ("R", "RightArm")):
        names = [f"{side}{j}" for j in ARM]
        for k in range(a.n):
            q = []
            for j in ARM:
                lo, hi = RANGE_L[j]
                v = rng.uniform(lo, hi)
                q.append(-v if side == "R" and j in ("ShoulderRoll", "ElbowRoll", "ElbowYaw", "WristYaw") else v)
            code, text, err = node.send(ctrl, names, q)
            e = max(abs(v) for v in err.values())
            rows.append({"ctrl": ctrl, "k": k, "code": code, "text": text, "err_max_rad": e,
                         "err": err, "q": q})
            print(f"{ctrl:9s} {k:2d} código {code:3d}  error máx {math.degrees(e):5.2f}°  {text}")
        # vuelve a una postura cómoda
        node.send(ctrl, names, [1.45, 0.1, 0.0, -0.1, -1.0] if side == "L" else [1.45, -0.1, 0.0, 0.1, 1.0])
    for side, ctrl in (("L", "LeftHand"), ("R", "RightHand")):
        names = [f"{side}{f}{p}" for f in FINGERS for p in ("Abd", "Prox", "Dist")]
        for pose, (ab, pr, di) in HAND_POSES.items():
            q = [v for _ in FINGERS for v in (ab, pr, di)]
            code, text, err = node.send(ctrl, names, q, t=1.0)
            e = max(abs(v) for v in err.values())
            worst = max(err, key=lambda n: abs(err[n]))
            rows.append({"ctrl": ctrl, "pose": pose, "code": code, "text": text, "err_max_rad": e, "err": err})
            print(f"{ctrl:9s} {pose:11s} código {code:3d}  error máx {math.degrees(e):5.2f}° ({worst})")
        node.send(ctrl, names, [0.0] * 12, t=1.0)
    with node.lock:
        s = np.array(node.stamps)
    d = np.diff(s)
    step = float(np.median(d))
    gaps = int(np.sum(d > 1.5 * step))
    back = int(np.sum(d <= 0))
    print(f"joint_states: {len(s)} mensajes, paso {1000 * step:.1f} ms, huecos {gaps}, repetidos/atrás {back}")
    summary = {"joint_states": {"n": len(s), "paso_ms": 1000 * step, "huecos": gaps, "repetidos": back}}
    for c in ("LeftArm", "RightArm", "LeftHand", "RightHand"):
        e = [r["err_max_rad"] for r in rows if r["ctrl"] == c]
        ok = sum(r["code"] == 0 for r in rows if r["ctrl"] == c)
        summary[c] = {"metas": len(e), "exitosas": ok, "err_mediana_deg": math.degrees(float(np.median(e))),
                      "err_max_deg": math.degrees(max(e))}
        print(f"{c:9s} {ok}/{len(e)} exitosas, error mediana {summary[c]['err_mediana_deg']:.2f}°, "
              f"máx {summary[c]['err_max_deg']:.2f}°")
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        json.dump({"resumen": summary, "metas": rows}, open(os.path.join(a.out, "report.json"), "w"), indent=1)
    exe.shutdown()
    spin.join(timeout=2)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
