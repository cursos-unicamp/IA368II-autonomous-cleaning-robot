#!/usr/bin/env python3
"""Crea en la escena abierta las cámaras RGB-D de config/cameras.yaml, en la pose de su marco óptico del URDF de
SAM, colgadas del cuerpo de CoppeliaSim que corresponde a su eslabón (Head → cuerpo de HeadPitch, l_wrist → la
Amazing Hand). Si ya existen (alias cam_<nombre>) se reemplazan. No guarda la escena (lo hace quien la llame).

    python3 sam_manipulacion/tools/add_cameras.py            # sobre la escena abierta (simulación detenida)

Convención: un sensor de CoppeliaSim mira por su +z con la imagen «arriba» en +y, así que su x apunta a la
izquierda de la imagen. Respecto del marco óptico de ROS (z adelante, x derecha, y abajo) es un giro de 180° en z.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

RZ_PI = kin.tf(kin.axis_angle([0, 0, 1], math.pi))


def mat(sim, h):
    return np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])


def body_of(sim, sam, urdf, ex, link):
    """Cuerpo de CoppeliaSim que lleva el eslabón `link` del URDF: el hijo dinámico de la junta revoluta más
    cercana hacia la raíz."""
    l = link
    while l in urdf.child_of:
        j = urdf.child_of[l]
        if j["type"] == "revolute":
            name = j["name"]
            hand = [h["coppelia"] for s in ex["manos"].values() for h in s["joints"] if h["name"] == name]
            if hand:
                jh = sim.getObject(hand[0])
            else:
                jh = [h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint) if sim.getObjectAlias(h, 0) == name][0]
            kids = sim.getObjectsInTree(jh, sim.sceneobject_shape, 3)
            return kids[0]
        l = j["parent"]
    return sam


def add(sim, cfg_path, urdf_path, export_path):
    ex = json.load(open(export_path))
    urdf = kin.Urdf(urdf_path)
    sam = sim.getObject(ex["robot"])
    T_w_bf = mat(sim, sam) @ np.array(ex["T_sam_base_footprint"])
    joints = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
    q = {n: sim.getJointPosition(joints[n]) * ex["signos"].get(n, 1) for n in ex["signos"]}
    out = {}
    for name, c in yaml.safe_load(open(cfg_path))["cameras"].items():
        alias = f"cam_{name}"
        try:
            sim.removeObjects([sim.getObject(f"/{alias}")])
        except Exception:
            pass
        for h in sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_visionsensor):
            if sim.getObjectAlias(h, 0) == alias:
                sim.removeObjects([h])
        optical = c["frame"].replace("_frame", "") + "_optical_frame"
        T = T_w_bf @ urdf.fk_link(optical, q) @ RZ_PI
        h = sim.createVisionSensor(1 | 2, [c["width"], c["height"], 0, 0],
                                   [c["near"], c["far"], math.radians(c["fov_deg"]), 0.02, 0.02, 0.02, 0, 0, 0, 0, 0])
        sim.setObjectAlias(h, alias)
        sim.setObjectMatrix(h, sim.handle_world, T[:3, :].reshape(-1).tolist())
        body = body_of(sim, sam, urdf, ex, c["parent"])
        sim.setObjectParent(h, body, True)
        out[name] = sim.getObjectAlias(h, 1)
        print(f"cámara {name}: {out[name]} ({c['width']}×{c['height']}, {c['fov_deg']}°) colgada de "
              f"{sim.getObjectAlias(body, 1)}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--cameras", default=os.path.join(PKG, "config", "cameras.yaml"))
    ap.add_argument("--urdf", default=os.path.join(PKG, "urdf", "sam.urdf"))
    ap.add_argument("--export", default=os.path.join(PKG, "config", "sam_export.json"))
    ap.add_argument("--save", default=None, help="guardar la escena en esta ruta")
    a = ap.parse_args()
    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sys.exit("la simulación debe estar detenida")
    add(sim, a.cameras, a.urdf, a.export)
    if a.save:
        sim.saveScene(os.path.abspath(a.save))
        print("escena guardada:", os.path.abspath(a.save))


if __name__ == "__main__":
    main()
