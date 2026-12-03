#!/usr/bin/env python3
"""Prueba del detector + mirada: por cada objeto de la barra pide su clase en /sam/objetivo, espera a que
/sam/objetos lo dé «estable» (cabeza quieta y objeto centrado) y compara su punto de agarre con la escena.

    ros2 launch sam_manipulacion bridge.launch.py casa:=true &  ros2 run sam_manipulacion detector &
    python3 sam_manipulacion/tools/detector_check.py --reps 4 --out results/sam/detector

Verdad: centro de la cara de arriba del objeto (posición de la escena + mitad de su alto), en base_footprint.
Entre repeticiones los objetos se reubican al azar sobre el lugar (--lugar; zona: 4–9 cm del borde, franja de
±0,32 m), sin solaparse. Clase correcta = la clase pedida es la que el detector asigna al objeto más cercano a la
verdad.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import kin  # noqa: E402
import build_house_manip as BH  # noqa: E402


class Check(Node):
    def __init__(self):
        super().__init__("sam_detector_check")
        self.last = None
        self.lock = threading.Lock()
        self.create_subscription(String, "/sam/objetos", self._o, 5)
        self.tgt = self.create_publisher(String, "/sam/objetivo", 2)

    def _o(self, m):
        with self.lock:
            self.last = json.loads(m.data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=4)
    ap.add_argument("--timeout", type=float, default=40.0, help="s reales hasta «estable» por objeto")
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--seed", type=int, default=2)
    ap.add_argument("--out", default=None)
    ap.add_argument("--lugar", default="mesa_cocina", choices=list(BH.PLACES))
    a = ap.parse_args()
    PL = BH.PLACES[a.lugar]
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    sim = RemoteAPIClient(port=a.port).require("sim")
    sam = sim.getObject(ex["robot"])
    T_sbf = np.array(ex["T_sam_base_footprint"])

    def T_w_bf():
        return np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]]) @ T_sbf
    H = {n: sim.getObject(f"/{n}") for n in BH.OBJECTS}
    rclpy.init()
    node = Check()
    exe = SingleThreadedExecutor()
    exe.add_node(node)
    th = threading.Thread(target=exe.spin, daemon=True)
    th.start()
    rng = np.random.default_rng(a.seed)
    rows = []
    for k in range(a.reps):
        if k > 0:   # reubicar a lo largo del borde sin solapar: medio largo de cada objeto + 5 cm de separación
            half = {n: max(BH.OBJECTS[n]["size"][:2]) / 2 for n in H}
            for _ in range(5000):
                ys = {n: rng.uniform(-0.32, 0.32) for n in H}
                order = sorted(H, key=lambda n: ys[n])
                if all(ys[b] - ys[a] > half[a] + half[b] + 0.05 for a, b in zip(order, order[1:])):
                    break
            Tw = T_w_bf()
            for n, h in H.items():
                long_ = BH.OBJECTS[n]["size"][1] > BH.OBJECTS[n]["size"][0] + 0.05   # plátano: a lo largo del borde
                x = PL["E"] + rng.uniform(0.04, 0.09)
                p = Tw @ np.array([x, ys[n], 0, 1.0])
                z = PL["top"] + BH.OBJECTS[n]["size"][2] / 2 + 0.001
                sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], z])
                sim.setObjectOrientation(h, sim.handle_world, [0, 0, math.pi / 2 + rng.uniform(-0.3, 0.3) * (0.3 if long_ else 1)])
                sim.resetDynamicObject(h)
            time.sleep(2.0)
        for n, h in H.items():
            node.tgt.publish(String(data=n))
            t0 = time.time()
            t_req = sim.getSimulationTime()
            got = None
            while time.time() - t0 < a.timeout:
                time.sleep(0.3)
                with node.lock:
                    m = node.last
                if (m and m.get("objetivo_pedido") == n and m["stamp"] > t_req + 0.5 and m["estable"]
                        and m["objetivo"] is not None):
                    got = m
                    break
            Tb = kin.inv(T_w_bf())
            truth = (Tb @ np.array(sim.getObjectPosition(h, sim.handle_world) + [1.0]))[:3]
            truth_top = truth + np.array([0, 0, BH.OBJECTS[n]["size"][2] / 2])
            if got is None:
                rows.append({"rep": k, "objeto": n, "estable": False, "real": truth_top.tolist()})
                print(f"rep {k} {n:15s} sin medición estable en {a.timeout:.0f} s")
                continue
            o = got["objetos"][got["objetivo"]]
            near = min(got["objetos"], key=lambda q: math.dist(q["grasp"][:2], truth_top[:2]))
            e = float(np.linalg.norm(np.array(o["grasp"][:2]) - truth_top[:2]))
            # alargados: lo que importa para agarrar es el error PERPENDICULAR al eje (como en Gazebo)
            ep = None
            if BH.OBJECTS[n]["size"][1] > BH.OBJECTS[n]["size"][0] + 0.05:
                yaw_t = sim.getObjectOrientation(h, sim.handle_world)[2] - math.atan2(T_w_bf()[1, 0], T_w_bf()[0, 0])
                axis = np.array([-math.sin(yaw_t), math.cos(yaw_t)])     # eje largo (y local del prisma)
                d = np.array(o["grasp"][:2]) - truth_top[:2]
                ep = float(abs(d @ np.array([-axis[1], axis[0]])))
            ez = o["grasp"][2] - truth_top[2]
            rows.append({"rep": k, "objeto": n, "estable": True, "clase": near["kind"], "clase_ok": near["kind"] == n,
                         "err_xy_mm": 1000 * e, "err_perp_mm": None if ep is None else 1000 * ep, "err_z_mm": 1000 * ez, "t_s": time.time() - t0,
                         "real": truth_top.tolist(), "est": o["grasp"], "n_objetos": len(got["objetos"])})
            print(f"rep {k} {n:15s} clase {near['kind']:15s} error XY {1000 * e:5.1f} mm"
                  + (f" (perpendicular al eje {1000 * ep:4.1f})" if ep is not None else "") + f"  Z {1000 * ez:+6.1f} mm  "
                  f"({time.time() - t0:4.1f} s, {len(got['objetos'])} objetos vistos)")
    node.tgt.publish(String(data=""))
    summ = {}
    for n in H:
        rs = [r for r in rows if r["objeto"] == n]
        ok = [r for r in rs if r["estable"]]
        summ[n] = {"medidas": f"{len(ok)}/{len(rs)}", "clase_ok": f"{sum(r['clase_ok'] for r in ok)}/{len(rs)}",
                   "err_xy_mm_mediana": round(float(np.median([r["err_xy_mm"] for r in ok])), 1) if ok else None,
                   "err_xy_mm_max": round(max(r["err_xy_mm"] for r in ok), 1) if ok else None,
                   "err_perp_mm_max": round(max(r["err_perp_mm"] for r in ok), 1) if ok and ok[0]["err_perp_mm"] is not None else None}
        print(n, summ[n])
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        json.dump({"resumen": summ, "reps": rows}, open(os.path.join(a.out, "report.json"), "w"), indent=1)
    exe.shutdown()
    th.join(timeout=2)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
