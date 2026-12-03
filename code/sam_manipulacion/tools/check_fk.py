#!/usr/bin/env python3
"""Compara la cinemática directa de un URDF con la escena de CoppeliaSim en posturas aleatorias.

Pone las juntas de SAM en N posturas al azar (simulación detenida, sin física), lee en el mundo el marco de
cada junta y de los eslabones de la mano, y lo compara con el FK del URDF llevado al mundo con
T_world_base_footprint (de export_scene.py). Devuelve las juntas a su posición; NO guarda la escena.

    python3 sam_manipulacion/tools/check_fk.py --urdf sam_manipulacion/urdf/sam.urdf --n 30
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

ARM = ("ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw")
TORSO = ("KneePitch", "HipPitch", "HipRoll", "HeadYaw", "HeadPitch")


def mat(sim, h):
    m = sim.getObjectMatrix(h, sim.handle_world)
    return np.vstack([np.array(m).reshape(3, 4), [0, 0, 0, 1]])


def rot_err_deg(A, B):
    c = (np.trace(A[:3, :3].T @ B[:3, :3]) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--export", default=os.path.join(PKG, "config", "sam_export.json"))
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--hands", action="store_true", help="comparar también las 12 juntas de cada mano")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    ex = json.load(open(a.export))
    T_wb = np.array(ex["T_world_base_footprint"])
    urdf = kin.Urdf(a.urdf)
    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sys.exit("la simulación debe estar detenida")
    sam = sim.getObject(ex["robot"])
    H = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
    allj = sim.getObjectsInTree(sam, sim.sceneobject_joint)
    saved = {h: sim.getJointPosition(h) for h in allj}

    # juntas a comparar: nombre URDF → handle de Coppelia
    names = {n: H[n] for n in TORSO} | {f"{s}{j}": H[f"{s}{j}"] for s in "LR" for j in ARM}
    hand_j = {}
    if a.hands:
        for side in ("Left", "Right"):
            for j in ex["manos"][side]["joints"]:
                hand_j[j["name"]] = sim.getObject(j["coppelia"])
    rng = np.random.default_rng(a.seed)
    rows = []
    try:
        for k in range(a.n):
            q = {}
            for n, h in (names | hand_j).items():
                cyc, iv = sim.getJointInterval(h)
                lo, hi = iv[0], iv[0] + iv[1]
                if n in TORSO:  # torso cerca de 0 (como en manipulación)
                    lo, hi = max(lo, -0.15), min(hi, 0.15)
                v = 0.0 if k == 0 else float(rng.uniform(lo, hi))
                q[n] = v
                sim.setJointPosition(h, v * ex["signos"].get(n, 1))
            for n, h in (names | hand_j).items():  # lo que la escena aceptó (recorta a los límites)
                q[n] = sim.getJointPosition(h) * ex["signos"].get(n, 1)
            for n, h in (names | hand_j).items():
                j = urdf.joints[n]
                Tu = T_wb @ urdf.fk_link(j["parent"], q) @ j["T"]
                Tc = mat(sim, h)
                rows.append({"pose": k, "joint": n, "err_mm": 1000 * float(np.linalg.norm(Tu[:3, 3] - Tc[:3, 3])),
                             "eje_deg": math.degrees(math.acos(max(-1, min(1, float(
                                 np.dot(Tu[:3, :3] @ np.asarray(j["axis"]) / np.linalg.norm(j["axis"]), Tc[:3, 2]))))))})
            # puntas: marco de la palma
            for side in ("Left", "Right"):
                hroot = [h for h in sim.getObjectsInTree(sam) if sim.getObjectAlias(h, 0) == f"Amazing_Hand_{side}"][0]
                lname = ex["manos"][side]["root_link"]
                if lname in {j["child"] for j in urdf.joints.values()}:
                    Tu = T_wb @ urdf.fk_link(lname, q)
                    Tc = mat(sim, hroot)
                    rows.append({"pose": k, "joint": lname, "err_mm": 1000 * float(np.linalg.norm(Tu[:3, 3] - Tc[:3, 3])),
                                 "eje_deg": rot_err_deg(Tu, Tc)})
    finally:
        for h, v in saved.items():
            sim.setJointPosition(h, v)
    by = {}
    for r in rows:
        by.setdefault(r["joint"], []).append(r)
    print(f"{'marco':22s} {'err mediana mm':>14s} {'máx mm':>8s} {'giro máx °':>10s}")
    worst = 0
    for n, rs in by.items():
        e = [r["err_mm"] for r in rs]
        d = [r["eje_deg"] for r in rs]
        worst = max(worst, max(e))
        print(f"{n:22s} {np.median(e):14.2f} {max(e):8.2f} {max(d):10.2f}")
    print(f"peor: {worst:.2f} mm en {a.n} posturas")
    if a.out:
        json.dump(rows, open(a.out, "w"), indent=0)


if __name__ == "__main__":
    main()
