#!/usr/bin/env python3
"""Pares de eslabones de SAM que chocan siempre o en la postura por defecto (como el MoveIt Setup Assistant).

Muestrea N posturas al azar de todas las juntas (dentro de sus límites) y la postura por defecto (todo en 0,
recortado a los límites) contra /check_state_validity de move_group, y cuenta los pares en contacto.

    python3 sam_manipulacion/tools/collision_pairs.py --n 1000      # escribe config/srdf_extra_pairs.yaml

  - Always: en contacto en ≥ --always (95 %) de las muestras → se desactiva.
  - Default: en contacto en la postura por defecto → se desactiva SÓLO si es estructural (dos eslabones del
    cuerpo fijo: base, Tibia, Pelvis, Hip); si interviene un brazo o una mano se informa y no se toca.
"""
import argparse
import collections
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

BODY = {"base_footprint", "Tibia", "Pelvis", "Hip", "torso"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default=os.path.join(PKG, "urdf", "sam.urdf"))
    ap.add_argument("--n", type=int, default=1000)
    ap.add_argument("--always", type=float, default=0.95)
    ap.add_argument("--out", default=os.path.join(PKG, "config", "srdf_extra_pairs.yaml"))
    a = ap.parse_args()
    u = kin.Urdf(a.urdf)
    joints = [(n, j["lower"], j["upper"]) for n, j in u.joints.items() if j["type"] == "revolute"]
    rclpy.init()
    node = Node("sam_collision_pairs")
    cli = node.create_client(GetStateValidity, "/check_state_validity")
    if not cli.wait_for_service(timeout_sec=20):
        raise SystemExit("no está move_group")

    def contacts(q):
        req = GetStateValidity.Request()
        req.robot_state = RobotState(joint_state=JointState(name=[n for n, *_ in joints], position=q),
                                     is_diff=False)
        req.group_name = ""
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        r = f.result()
        return {frozenset((c.contact_body_1, c.contact_body_2)) for c in r.contacts}

    default = contacts([float(min(max(0.0, lo), hi)) for _, lo, hi in joints])
    rng = np.random.default_rng(7)
    count = collections.Counter()
    t = time.time()
    for k in range(a.n):
        q = [float(rng.uniform(lo, hi)) for _, lo, hi in joints]
        for p in contacts(q):
            count[p] += 1
    print(f"{a.n} muestras en {time.time() - t:.0f} s")
    out = []
    print("en contacto en la postura por defecto:")
    for p in sorted(default, key=sorted):
        l1, l2 = sorted(p)
        frac = count[p] / a.n
        structural = l1 in BODY and l2 in BODY
        print(f"   {l1:22s} {l2:22s} {100 * frac:5.1f} % de las muestras  {'→ se desactiva' if structural else '(no se toca)'}")
        if structural:
            out.append({"link1": l1, "link2": l2, "reason": "Default"})
    print("siempre en contacto (≥ %.0f %%):" % (100 * a.always))
    for p, c in count.most_common():
        if c / a.n < a.always:
            break
        l1, l2 = sorted(p)
        print(f"   {l1:22s} {l2:22s} {100 * c / a.n:5.1f} %")
        if not any(o["link1"] == l1 and o["link2"] == l2 for o in out):
            out.append({"link1": l1, "link2": l2, "reason": "Always"})
    print("más frecuentes (para revisar):")
    for p, c in count.most_common(15):
        l1, l2 = sorted(p)
        print(f"   {l1:22s} {l2:22s} {100 * c / a.n:5.1f} %")
    with open(a.out, "w") as f:
        f.write("# GENERADO por sam_manipulacion/tools/collision_pairs.py (lo lee make_srdf.py).\n")
        yaml.safe_dump(out, f, sort_keys=False)
    print(f"escrito {a.out}: {len(out)} pares")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
