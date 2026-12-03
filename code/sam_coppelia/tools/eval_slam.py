#!/usr/bin/env python3
"""Evalúa un mapeo de la casa con las métricas de la Fase 1 (pepper_multilaser_slam/evaluate.py).

    python3 sam_coppelia/tools/eval_slam.py results/coppelia/slam/vacia_r1

Necesita en la carpeta trajectory.csv y map_world.yaml (map.yaml pasado al mundo con
map_to_world.py). Referencia: maps/house_floorplan_laser.yaml (la casa cortada a la altura del láser,
0.22 m). Escribe metrics.json y overlay.png (mapa del SLAM en gris, referencia en rojo, trayectorias).
"""
import json
import os
import sys

import numpy as np
from PIL import Image

from pepper_multilaser_slam.evaluate import load_map, load_traj, map_metrics, traj_metrics

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    exp = sys.argv[1]
    ref = load_map(os.path.join(PKG, "maps", "house_floorplan_laser.yaml"))
    m = load_map(os.path.join(exp, "map_world.yaml"))
    tr = load_traj(os.path.join(exp, "trajectory.csv"))
    slam, (sx, sy, _) = traj_metrics(tr, "slam")
    odom, (oxx, oyy, _) = traj_metrics(tr, "odom")
    r = {"duration_s": float(tr["t"][-1] - tr["t"][0]),
         "path_m": float(np.sum(np.hypot(np.diff(tr["gt_x"]), np.diff(tr["gt_y"])))),
         "slam": slam, "odom": odom, "map": map_metrics(m, ref)}
    with open(os.path.join(exp, "metrics.json"), "w") as f:
        json.dump(r, f, indent=2)
    print(json.dumps(r, indent=2))

    # superposición en la rejilla del mapa del SLAM
    img = np.stack([m["img"]] * 3, -1).astype(np.uint8)
    h, w = m["img"].shape
    ox, oy = m["origin"]
    res = m["res"]

    def put(xs, ys, color, size=0):
        c = np.floor((np.asarray(xs) - ox) / res).astype(int)
        rr = h - 1 - np.floor((np.asarray(ys) - oy) / res).astype(int)
        for d in range(-size, size + 1):
            ok = (rr + d >= 0) & (rr + d < h) & (c >= 0) & (c < w)
            img[rr[ok] + d, c[ok]] = color

    put(ref["occ_pts"][:, 0], ref["occ_pts"][:, 1], (230, 40, 40))
    put(tr["gt_x"], tr["gt_y"], (0, 0, 0))
    put(oxx, oyy, (150, 150, 150))
    put(sx, sy, (30, 120, 255))
    Image.fromarray(img).resize((w * 4, h * 4), Image.NEAREST).save(os.path.join(exp, "overlay.png"))


if __name__ == "__main__":
    main()
