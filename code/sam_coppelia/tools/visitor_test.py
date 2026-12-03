#!/usr/bin/env python3
"""Prueba de visitantes (tarea 4): desde varios lugares, llama a SAM y mide a quién va.

    python3 sam_coppelia/tools/visitor_test.py results/coppelia/visitors/r1 [lugar ...]
    python3 sam_coppelia/tools/visitor_test.py results/coppelia/visitors/r1 --summary   # rehace summary.md

Necesita visitors.launch.py en marcha (escena con personas). Por cada lugar: /pepper/go_to lugar,
espera a llegar, /pepper/visitor_call "hola sam", espera /pepper/visitor_status (reached | nobody |
nav_failed | error), mide y termina la charla con /pepper/visitor_done. Compara con las personas
quietas de config/house.yaml (ground truth): error de la posición estimada de la persona elegida,
distancia final real robot–persona y si eligió la más cercana (en línea recta; no mira paredes).
Escribe calls.jsonl y summary.md.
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
from std_msgs.msg import String

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT = ["pasillo", "sala", "cocina", "dormitorio", "comedor", "distribuidor"]


class Tester(Node):
    def __init__(self):
        super().__init__("visitor_test", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.go = self.create_publisher(String, "/pepper/go_to", 10)
        self.call = self.create_publisher(String, "/pepper/visitor_call", 10)
        self.done = self.create_publisher(String, "/pepper/visitor_done", 10)
        self.place = self.vis = self.gt = None
        self.create_subscription(String, "/pepper/place_status", lambda m: setattr(self, "place", json.loads(m.data)), 10)
        self.create_subscription(String, "/pepper/visitor_status", self.on_vis, 10)
        self.create_subscription(Odometry, "/sam/odom_groundtruth", self.on_gt, 10)

    def on_vis(self, m):
        d = json.loads(m.data)
        if d["phase"] in ("approaching",):
            self.target = d.get("target")
        self.vis = d

    def on_gt(self, m):
        self.gt = (m.pose.pose.position.x, m.pose.pose.position.y)

    def wait(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end and not cond():
            rclpy.spin_once(self, timeout_sec=0.1)
        return cond()


def write_summary(rows, out):
    """summary.md. Si la persona elegida está a > 0.5 m de toda persona quieta, era una de las que caminan
    (parada en su ruta): cuenta como error de elección y no entra en el error de posición."""
    for r in rows:
        if r.get("target_err_m", 0) > 0.5:
            r["chosen"] = "caminante"
    reached = [r for r in rows if r["result"] == "reached"]
    good = [r for r in reached if r.get("chosen") != "caminante"]
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write(f"# Visitantes: {len(reached)}/{len(rows)} llamadas con acercamiento, {len(good)} a una persona quieta\n\n"
                "| lugar | resultado | persona elegida | error posición [m] | dist. final [m] | más cercana (recta) |\n"
                "|---|---|---|---|---|---|\n")
        for r in rows:
            err = r.get("target_err_m", "-") if r.get("chosen") != "caminante" else "-"
            f.write(f"| {r['place']} | {r['result']} | {r.get('chosen', '-')} | {err} | "
                    f"{r.get('final_dist_m', '-') if err != '-' else '-'} | {r['nearest']} ({r['nearest_dist']} m) |\n")
        if good:
            f.write(f"\nMedia con persona quieta: error de posición {sum(r['target_err_m'] for r in good) / len(good):.3f} m, "
                    f"distancia final {sum(r['final_dist_m'] for r in good) / len(good):.2f} m. "
                    "\"Más cercana (recta)\" no mira paredes.\n")


def main():
    out = sys.argv[1]
    if len(sys.argv) > 2 and sys.argv[2] == "--summary":     # rehacer summary.md desde calls.jsonl
        write_summary([json.loads(l) for l in open(os.path.join(out, "calls.jsonl"))], out)
        print(open(os.path.join(out, "summary.md")).read())
        return
    places = sys.argv[2:] or DEFAULT
    os.makedirs(out, exist_ok=True)
    cfg = yaml.safe_load(open(os.path.join(PKG, "config", "house.yaml"), encoding="utf-8"))
    people = {p["name"]: (p["x"], p["y"]) for p in cfg["people_static"]}
    rclpy.init()
    n = Tester()
    n.wait(lambda: n.gt is not None and n.call.get_subscription_count() > 0, 30)
    rows = []
    with open(os.path.join(out, "calls.jsonl"), "w") as f:
        for pl in places:
            n.place = None
            n.go.publish(String(data=pl))
            n.wait(lambda: n.place is not None and n.place["phase"] in ("arrived", "failed", "unknown"), 400)
            start = n.gt
            n.vis, n.target = None, None
            t0 = time.time()
            n.call.publish(String(data="hola sam"))
            n.wait(lambda: n.vis is not None and n.vis["phase"] in ("reached", "nobody", "nav_failed", "error"), 600)
            phase = n.vis["phase"] if n.vis else "timeout"
            n.wait(lambda: False, 1.0)
            end = n.gt
            near = min(people, key=lambda k: math.dist(people[k], start))
            row = {"place": pl, "result": phase, "wall_s": round(time.time() - t0, 1), "start": [round(v, 2) for v in start],
                   "nearest": near, "nearest_dist": round(math.dist(people[near], start), 2)}
            if n.target:
                chosen = min(people, key=lambda k: math.dist(people[k], n.target))
                row.update(target=[round(v, 2) for v in n.target], chosen=chosen,
                           target_err_m=round(math.dist(people[chosen], n.target), 3),
                           final_dist_m=round(math.dist(people[chosen], end), 3), chose_nearest=chosen == near)
            rows.append(row)
            f.write(json.dumps(row) + "\n")
            f.flush()
            print(row, flush=True)
            n.done.publish(String(data="adiós"))
            n.wait(lambda: n.vis is not None and n.vis["phase"] == "done", 10)
    write_summary(rows, out)
    print(open(os.path.join(out, "summary.md")).read())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
