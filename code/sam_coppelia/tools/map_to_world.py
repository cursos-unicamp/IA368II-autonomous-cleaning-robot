#!/usr/bin/env python3
"""Pasa el mapa del SLAM al frame "world" de CoppeliaSim.

slam_toolbox crea el frame `map` en la pose de arranque del robot (en la casa, (7.9, 0.7) mirando a
-x). Para que los lugares, las rutas de config/house.yaml y el ground truth estén en las mismas
coordenadas que el mapa de Nav2, se gira y traslada la imagen: map = world.

    python3 sam_coppelia/tools/map_to_world.py results/.../map.yaml results/.../trajectory.csv \
        sam_coppelia/maps/house [--block sam_coppelia/config/house.yaml]

Con --block marca como ocupados los segmentos `nav_blocked` del yaml (paredes virtuales), deja libres los
rectángulos `nav_clear` (muebles quitados o movidos después del SLAM), ocupa los `nav_fill` (dónde quedó un
mueble movido: la mesa de la sala) y pinta los `bins`
(basureros, agregados después del SLAM). Medido el 2026-11-28 (results/coppelia/integracion_manip): con los
cambios de la manipulación el láser sólo ve distinto los basureros y la silla, así que no hizo falta rehacer el SLAM.

La pose de `map` en el mundo sale de la primera muestra de trajectory.csv: ground truth · (pose del
SLAM)⁻¹. Remuestreo por vecino más cercano.
"""
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image


def main():
    args = sys.argv[1:]
    block = None
    if "--block" in args:
        i = args.index("--block")
        block = args[i + 1]
        del args[i:i + 2]
    src_yaml, traj, out = args[:3]
    meta = yaml.safe_load(open(src_yaml))
    img = np.array(Image.open(os.path.join(os.path.dirname(src_yaml), meta["image"])))
    res = meta["resolution"]
    ox, oy = meta["origin"][:2]
    d = np.genfromtxt(traj, delimiter=",", names=True)
    # T_world_map = T_world_base(gt) · T_map_base(slam)^-1 en la primera muestra
    gx, gy, gth = float(d["gt_x"][0]), float(d["gt_y"][0]), float(d["gt_yaw"][0])
    sx, sy, sth = float(d["slam_x"][0]), float(d["slam_y"][0]), float(d["slam_yaw"][0])
    th = gth - sth
    c, s = math.cos(th), math.sin(th)
    tx, ty = gx - (c * sx - s * sy), gy - (s * sx + c * sy)

    h, w = img.shape
    # esquinas del mapa en el mundo -> caja del mapa nuevo
    corners = np.array([[ox, oy], [ox + w * res, oy], [ox, oy + h * res], [ox + w * res, oy + h * res]])
    wc = np.column_stack([tx + c * corners[:, 0] - s * corners[:, 1], ty + s * corners[:, 0] + c * corners[:, 1]])
    nx0, ny0 = np.floor(wc.min(0) / res) * res
    nx1, ny1 = np.ceil(wc.max(0) / res) * res
    W, H = int(round((nx1 - nx0) / res)), int(round((ny1 - ny0) / res))
    # para cada celda nueva (centro en el mundo) -> punto en el frame map -> celda vieja
    cols, rows = np.meshgrid(np.arange(W), np.arange(H))
    xw = nx0 + (cols + 0.5) * res
    yw = ny0 + (H - rows - 0.5) * res
    xm = c * (xw - tx) + s * (yw - ty)
    ym = -s * (xw - tx) + c * (yw - ty)
    oc = np.floor((xm - ox) / res).astype(int)
    orow = h - 1 - np.floor((ym - oy) / res).astype(int)
    ok = (oc >= 0) & (oc < w) & (orow >= 0) & (orow < h)
    new = np.full((H, W), 205, np.uint8)
    new[ok] = img[orow[ok], oc[ok]]

    if block:
        for (x0, y0), (x1, y1) in yaml.safe_load(open(block, encoding="utf-8")).get("nav_blocked", []):
            n = int(math.hypot(x1 - x0, y1 - y0) / (res / 3)) + 2
            for t in np.linspace(0, 1, n):
                cx = int((x0 + t * (x1 - x0) - nx0) / res)
                cy = H - 1 - int((y0 + t * (y1 - y0) - ny0) / res)
                if 0 <= cx < W and 0 <= cy < H:
                    new[max(cy - 1, 0):cy + 2, max(cx - 1, 0):cx + 2] = 0   # 3 celdas de grosor
        print("paredes virtuales de", block)
        cfg = yaml.safe_load(open(block, encoding="utf-8"))

        def box(x0, x1, y0, y1):
            c0, c1 = int((x0 - nx0) / res), int(np.ceil((x1 - nx0) / res))
            r0, r1 = H - int(np.ceil((y1 - ny0) / res)), H - int((y0 - ny0) / res)
            return slice(max(r0, 0), min(r1, H)), slice(max(c0, 0), min(c1, W))
        # muebles quitados de la casa después del SLAM (rectángulos [x0, x1, y0, y1] → libre; antes de las
        # paredes virtuales, que se repintan encima)
        for x0, x1, y0, y1 in cfg.get("nav_clear", []):
            new[box(x0, x1, y0, y1)] = 254
        # muebles movidos después del SLAM (rectángulos [x0, x1, y0, y1] → ocupado): la mesa de la sala corrida
        for x0, x1, y0, y1 in cfg.get("nav_fill", []):
            new[box(x0, x1, y0, y1)] = 0
        # obstáculos fijos agregados después del SLAM: los basureros (cuadrados de BIN, 0.24 m)
        for b in cfg.get("bins", []):
            hl = b.get("size", 0.24) / 2
            new[box(b["xy"][0] - hl, b["xy"][0] + hl, b["xy"][1] - hl, b["xy"][1] + hl)] = 0
        if cfg.get("nav_clear"):        # repintar las paredes virtuales por si un rectángulo las tocó
            for (x0, y0), (x1, y1) in cfg.get("nav_blocked", []):
                n = int(math.hypot(x1 - x0, y1 - y0) / (res / 3)) + 2
                for t in np.linspace(0, 1, n):
                    cx = int((x0 + t * (x1 - x0) - nx0) / res)
                    cy = H - 1 - int((y0 + t * (y1 - y0) - ny0) / res)
                    if 0 <= cx < W and 0 <= cy < H:
                        new[max(cy - 1, 0):cy + 2, max(cx - 1, 0):cx + 2] = 0
        print(f"{len(cfg.get('nav_clear', []))} zonas despejadas, {len(cfg.get('nav_fill', []))} ocupadas, "
              f"{len(cfg.get('bins', []))} basureros")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    Image.fromarray(new).save(out + ".pgm")
    m = dict(meta)
    m["image"] = os.path.basename(out) + ".pgm"
    m["origin"] = [round(float(nx0), 3), round(float(ny0), 3), 0.0]
    with open(out + ".yaml", "w") as f:
        yaml.safe_dump(m, f, sort_keys=False)
    print(f"map en el mundo: pose ({tx:.3f}, {ty:.3f}, {math.degrees(th):.1f}°) -> {out}.yaml ({W}x{H})")


if __name__ == "__main__":
    main()
