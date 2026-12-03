#!/usr/bin/env python3
"""Fotos de referencia de las MODIFICACIONES de una escena de banco (cama elevada sobre cubos, cojín del sofá,
basureros, posición de SAM), para trasladarlas después al escenario completo de la casa.

Usa sensores de visión temporales (se borran al terminar; la escena no se guarda). Con la simulación corriendo o
detenida.

    python3 sam_manipulacion/tools/fotos_escenario.py --lugar cama --out results/sam/escenario/cama
"""
import argparse
import math
import os
import sys

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_house_manip as BH  # noqa: E402


def vistas(lugar):
    """{nombre: (ojo, objetivo)} en el marco del mundo, calculadas del rectángulo del mueble"""
    pl = BH.PLACES[lugar]
    (x0, x1), (y0, y1), top = pl["x"], pl["y"], pl["top"]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    # n: del mueble hacia SAM (normal del borde); t: a lo largo del borde
    n = {"-x": [-1, 0], "+x": [1, 0], "-y": [0, -1], "+y": [0, 1]}[pl["borde"]]
    n, t = np.array(n + [0.0]), np.array([-n[1], n[0], 0.0])
    edge = {"-x": x0, "+x": x1, "-y": y0, "+y": y1}[pl["borde"]]
    robot = (np.array([edge, pl["pos"], 0.0]) if pl["borde"] in ("-x", "+x") else np.array([pl["pos"], edge, 0.0]))
    robot += n * pl["E"]
    mid = (robot + np.array([cx, cy, 0.0])) / 2
    v = {
        # todo junto: mueble, SAM y los basureros detrás de SAM (en diagonal, desde arriba)
        "general": (robot + 1.6 * n - 1.4 * t + [0, 0, 1.9], mid + [0, 0, 0.3]),
        # de costado, a lo largo del borde: la distancia de SAM al mueble y la altura de la superficie
        "costado": (robot - 1.4 * t + 0.15 * n + [0, 0, top + 0.2], robot - 0.15 * n + [0, 0, top - 0.1]),
        # por encima del hombro de SAM: la superficie y los objetos
        "hombro": (robot + 0.35 * n + 0.25 * t + [0, 0, 1.45], robot - 0.45 * n + [0, 0, top]),
    }
    if pl.get("elevar"):
        # una pata sobre su cubo, de cerca y a ras del piso; el mueble entero, bajo
        v["cubo_pata"] = ([x0 - 0.45, y0 - 0.45, 0.30], [x0 + 0.06, y0 + 0.06, pl["elevar"] / 2])
        v["mueble_elevado"] = ([x0 - 1.0, y0 - 1.2, 0.45], [cx, cy, 0.2])
    if pl.get("cojin"):
        v["cojin"] = (np.array([cx, cy, 0.0]) + 1.2 * n + [0, 0, top + 0.5], [cx, cy, top - 0.04])
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lugar", default="cama", choices=list(BH.PLACES))
    ap.add_argument("--out", required=True)
    ap.add_argument("--port", type=int, default=23000)
    a = ap.parse_args()
    from PIL import Image
    sim = RemoteAPIClient(port=a.port).require("sim")
    os.makedirs(a.out, exist_ok=True)
    h = sim.createVisionSensor(1 | 2, [1280, 800, 0, 0], [0.01, 8.0, math.radians(60), 0.1, 0, 0, 0, 0, 0, 0, 0])
    try:
        for nombre, (ojo, obj) in vistas(a.lugar).items():
            e, t = np.array(ojo, float), np.array(obj, float)
            z = (t - e) / np.linalg.norm(t - e)
            x = np.cross([0, 0, 1.0], z)
            x /= np.linalg.norm(x)
            M = np.c_[-x, -np.cross(z, x), z, e]
            sim.setObjectMatrix(h, sim.handle_world, M.reshape(-1).tolist())
            sim.handleVisionSensor(h)
            img, res = sim.getVisionSensorImg(h)
            f = os.path.join(a.out, f"{a.lugar}_{nombre}.png")
            Image.frombytes("RGB", (res[0], res[1]), bytes(img)).save(f)
            print(f)
    finally:
        sim.removeObjects([h])


if __name__ == "__main__":
    main()
