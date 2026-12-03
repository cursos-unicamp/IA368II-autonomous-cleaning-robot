#!/usr/bin/env python3
"""Colisión del cuerpo de SAM para MoveIt: exporta las formas respondables de la escena (brazos, cabeza, torso,
cadera) a STL en el marco del eslabón del URDF → meshes/sam_body/<link>.stl y config/sam_body.json.

Por qué: el URDF heredaba la colisión de esos eslabones de Pepper, cuyas mallas no son las de SAM. MoveIt daba
choques que en la física no existen (LBicep–LForeArm con el codo doblado, Head–LForeArm y RForeArm–torso con el
torso inclinado) y rechazaba retiradas válidas; el movimiento directo que quedaba como alternativa trababa el
brazo sobre la barra. Con estas mallas MoveIt ve lo mismo que la física. make_urdf.py las usa si existe el JSON.

    python3 sam_manipulacion/tools/export_body.py     # CoppeliaSim con SAM abierto (simulación detenida o no)

Las mallas se llevan al marco del eslabón con la FK del URDF y las juntas leídas de la escena (la FK reproduce la
escena a 0,00 mm, tools/check_fk.py), así que no dependen de la postura en que esté SAM al exportar.
"""
import argparse
import json
import os
import sys

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import kin  # noqa: E402
from export_scene import mat, write_stl  # noqa: E402

# forma respondable de la escena → eslabón del URDF
SHAPES = {"torso_respondable": "torso", "Head_respondable": "Head", "Neck_respondable": "Neck",
          "Hips_respondable": "Hip", "Pelvis_respondable": "Pelvis", "Tibia_respondable": "Tibia"}
for s in "LR":
    for part in ("Shoulder", "Bicep", "Elbow", "ForeArm"):
        SHAPES[f"{s}{part}_respondable"] = f"{s}{part}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    a = ap.parse_args()
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    sim = RemoteAPIClient(port=a.port).require("sim")
    sam = sim.getObject(ex["robot"])
    urdf = kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf"))
    J = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
    q = {n: sim.getJointPosition(J[n]) * ex["signos"].get(n, 1) for n in ex["signos"]}
    T_w_bf = mat(sim, sam, sim.handle_world) @ np.array(ex["T_sam_base_footprint"])
    out_dir = os.path.join(PKG, "meshes", "sam_body")
    os.makedirs(out_dir, exist_ok=True)
    res = {}
    for shape, link in SHAPES.items():
        h = sim.getObject(f"{ex['robot']}/{shape}")
        v, idx, _ = sim.getShapeMesh(h)                      # vértices en el marco de la forma
        V = np.asarray(v, float).reshape(-1, 3)
        T = kin.inv(T_w_bf @ urdf.fk_link(link, q)) @ mat(sim, h, sim.handle_world)
        V = V @ T[:3, :3].T + T[:3, 3]
        n = write_stl(os.path.join(out_dir, f"{link}.stl"), V, idx)
        res[link] = {"mesh": f"{link}.stl", "coppelia": f"{ex['robot']}/{shape}", "triangles": n}
        print(f"{shape:24s} → {link:9s} {n} triángulos")
    json.dump(res, open(os.path.join(PKG, "config", "sam_body.json"), "w"), indent=1)
    print("escrito config/sam_body.json")


if __name__ == "__main__":
    main()
