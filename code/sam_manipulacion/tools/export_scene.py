#!/usr/bin/env python3
"""Exporta de la escena de CoppeliaSim lo que hace falta para el URDF de SAM, sin modificar la escena.

  1. Alinea la escena con el URDF de Pepper: pone las juntas de SAM en 0 (simulación detenida), toma la
     posición y el eje de cada junta de Pepper en el mundo y calcula la transformación mundo → base_footprint
     que mejor las superpone (Kabsch). Da el residuo por junta (¿son los brazos de Pepper?) y el signo de cada
     junta (¿giran igual?).
  2. Recorre las dos Amazing Hand: cuerpos dinámicos → eslabones, juntas → juntas, formas estáticas →
     visuales, formas respondables → colisión. Todo en el marco de l_wrist / r_wrist del URDF de Pepper.
     Las mallas se escriben en STL (marco de la forma).
  3. Devuelve las juntas a su posición y NO guarda la escena.

    python3 sam_manipulacion/tools/export_scene.py --pepper-urdf /ruta/pepper.urdf --port 23000

Salida: sam_manipulacion/config/sam_export.json y sam_manipulacion/meshes/amazing_hand/*.stl
"""
import argparse
import json
import math
import os
import struct
import sys

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

PEPPER_JOINTS = ["KneePitch", "HipPitch", "HipRoll", "HeadYaw", "HeadPitch"] + [
    f"{s}{j}" for s in "LR" for j in ("ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw")]
FINGERS = {"index_finger": "Index", "middle_finger": "Middle", "ring_finger": "Ring", "thumb": "Thumb"}


def mat(sim, h, rel):
    m = sim.getObjectMatrix(h, rel)
    return np.vstack([np.array(m).reshape(3, 4), [0, 0, 0, 1]])


def write_stl(path, verts, idx):
    v = np.asarray(verts, float).reshape(-1, 3)
    f = np.asarray(idx, int).reshape(-1, 3)
    with open(path, "wb") as fh:
        fh.write(b"sam_manipulacion export".ljust(80, b" "))
        fh.write(struct.pack("<I", len(f)))
        for a, b, c in f:
            n = np.cross(v[b] - v[a], v[c] - v[a])
            nn = np.linalg.norm(n)
            n = n / nn if nn > 0 else n
            fh.write(struct.pack("<12fH", *n, *v[a], *v[b], *v[c], 0))
    return len(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--pepper-urdf", required=True)
    ap.add_argument("--robot", default="/Sam")
    ap.add_argument("--out", default=os.path.join(PKG, "config", "sam_export.json"))
    ap.add_argument("--meshes", default=os.path.join(PKG, "meshes", "amazing_hand"))
    a = ap.parse_args()

    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sys.exit("la simulación debe estar detenida")
    sam = sim.getObject(a.robot)
    joints = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
    all_j = sim.getObjectsInTree(sam, sim.sceneobject_joint)
    saved = {h: sim.getJointPosition(h) for h in all_j}
    try:
        for h in all_j:
            sim.setJointPosition(h, 0.0)
        out = export(sim, sam, joints, kin.Urdf(a.pepper_urdf), a)
    finally:
        for h, v in saved.items():
            sim.setJointPosition(h, v)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(out, open(a.out, "w"), indent=1, ensure_ascii=False)
    print("escrito", a.out)


def export(sim, sam, joints, urdf, a):
    # --- 1. alineación con Pepper -----------------------------------------------------------------
    # Las juntas con límites que no incluyen el 0 (ShoulderRoll 0,5–89,5°, ElbowRoll −89,5…−0,5°) quedan en su
    # límite: todo se compara en la postura que realmente tiene la escena (q_ref), no en q = 0.
    q_ref = {n: sim.getJointPosition(joints[n]) for n in PEPPER_JOINTS}
    P, Q, axes = [], [], {}
    for n in PEPPER_JOINTS:
        Tu, au = urdf.joint_frame(n, q_ref)
        Tc = mat(sim, joints[n], sim.handle_world)
        P.append(Tu[:3, 3])
        Q.append(Tc[:3, 3])
        axes[n] = (au, Tc[:3, 2])
    P, Q = np.array(P), np.array(Q)
    R, t = kin.kabsch(P, Q)                       # base_footprint → mundo
    T_wb = kin.tf(R, t)
    res = np.linalg.norm((R @ P.T).T + t - Q, axis=1)
    sign, align = {}, []
    for n, (au, ac) in axes.items():
        d = float(np.dot(R @ au, ac))
        sign[n] = 1 if d > 0 else -1
        align.append({"joint": n, "residuo_mm": round(1000 * float(res[PEPPER_JOINTS.index(n)]), 2),
                      "coseno_ejes": round(d, 4), "signo": sign[n]})
    print("alineación: residuo máx %.2f mm" % (1000 * res.max()))
    for r_ in align:
        print("  ", r_)
    # marcos de las juntas de Pepper en la escena (q = 0): el URDF de SAM los toma de aquí
    pepper_frames = {n: mat(sim, joints[n], sim.handle_world).tolist() for n in PEPPER_JOINTS}

    # base de SAM (diferencial, distinta de la de Pepper): formas fijas respecto de base_footprint
    os.makedirs(a.meshes, exist_ok=True)
    base_dir = os.path.join(os.path.dirname(a.meshes), "sam_base")
    os.makedirs(base_dir, exist_ok=True)
    T_bw = kin.inv(T_wb)
    knee = joints["KneePitch"]
    base = {"visual": [], "collision": []}

    def base_walk(h):
        for c in sim.getObjectsInTree(h, sim.handle_all, 3):
            al = sim.getObjectAlias(c, 0)
            if c == knee or "ultrasonic" in al:
                continue
            if sim.getObjectType(c) == sim.sceneobject_shape:
                base_shape(c)
            base_walk(c)

    def base_shape(h):
        static = sim.getObjectInt32Param(h, sim.shapeintparam_static)
        resp = sim.getObjectInt32Param(h, sim.shapeintparam_respondable)
        if not static and not resp:
            return
        v, idx, _ = sim.getShapeMesh(h)
        fname = sim.getObjectAlias(h, 1).strip("/").replace("/", "__") + ".stl"
        nt = write_stl(os.path.join(base_dir, fname), v, idx)
        e = {"mesh": fname, "origin": (T_bw @ mat(sim, h, sim.handle_world)).tolist(), "triangles": nt}
        (base["collision"] if resp else base["visual"]).append(e)

    base_shape(sam)
    base_walk(sam)
    print(f"base: {len(base['visual'])} visuales, {len(base['collision'])} de colisión")

    # --- 2. manos -----------------------------------------------------------------------------------
    os.makedirs(a.meshes, exist_ok=True)
    hands = {}
    for side, wrist_link, prefix in (("Left", "l_wrist", "l"), ("Right", "r_wrist", "r")):
        S = side[0]
        root = [h for h in sim.getObjectsInTree(sam) if sim.getObjectAlias(h, 0) == f"Amazing_Hand_{side}"][0]
        T_w_wrist = T_wb @ urdf.fk_link(wrist_link, q_ref)
        T_wrist_w = kin.inv(T_w_wrist)
        wrist_joint = joints[f"{S}WristYaw"]
        siblings = [sim.getObjectAlias(h, 1) for h in sim.getObjectsInTree(wrist_joint, sim.handle_all, 3)]

        def finger_of(h):
            p = sim.getObjectAlias(h, 1)
            for k, v in FINGERS.items():
                if f"/{k}" in p or p.endswith(k):
                    return v
            # el índice no lleva su nombre en las formas hijas (alias sin prefijo): se busca por ancestro
            x = h
            while x != root and x != -1:
                al = sim.getObjectAlias(x, 0)
                if al in FINGERS:
                    return FINGERS[al]
                x = sim.getObjectParent(x)
            return None

        links, jnts = {}, []
        link_of = {}   # handle del cuerpo dinámico (o de la junta que lo crea) → nombre de eslabón
        frame_of = {}  # nombre de eslabón → T mundo (a q = 0)

        root_name = f"{prefix}_ah_palm"
        links[root_name] = {"visual": [], "collision": [], "mass": 0.0}
        link_of[root] = root_name
        frame_of[root_name] = mat(sim, root, sim.handle_world)
        kinds = {"proximal_up_respondable": "base", "proximal_respondable": "proximal",
                 "distal_respondable": "distal"}
        jkind = {"abd": "Abd", "proxi_joint": "Prox", "dist_joint": "Dist"}

        def walk(h, parent_link):
            for c in sim.getObjectsInTree(h, sim.handle_all, 3):  # hijos directos
                t = sim.getObjectType(c)
                al = sim.getObjectAlias(c, 0)
                if t == sim.sceneobject_joint:
                    finger = finger_of(c)
                    kind = "abd" if al in FINGERS else al
                    jname = f"{S}{finger}{jkind.get(kind, kind)}"
                    # el cuerpo hijo de la junta
                    kids = [k for k in sim.getObjectsInTree(c, sim.sceneobject_shape, 3)
                            if sim.getObjectInt32Param(k, sim.shapeintparam_static) == 0]
                    if len(kids) != 1:
                        raise RuntimeError(f"{sim.getObjectAlias(c, 1)}: {len(kids)} cuerpos hijos")
                    body = kids[0]
                    bk = kinds.get(sim.getObjectAlias(body, 0), sim.getObjectAlias(body, 0))
                    lname = f"{prefix}_ah_{finger.lower()}_{bk}"
                    Tj = mat(sim, c, sim.handle_world)
                    cyc, iv = sim.getJointInterval(c)
                    jnts.append({"name": jname, "parent": parent_link, "child": lname,
                                 "origin": (kin.inv(frame_of[parent_link]) @ Tj).tolist(),
                                 "lower": iv[0], "upper": iv[0] + iv[1],
                                 "effort": sim.getJointTargetForce(c),
                                 "velocity": sim.getObjectFloatParam(c, sim.jointfloatparam_maxvel)
                                 if hasattr(sim, "jointfloatparam_maxvel") else 1.0,
                                 "coppelia": sim.getObjectAlias(c, 1)})
                    links[lname] = {"visual": [], "collision": [], "mass": 0.0}
                    frame_of[lname] = Tj
                    link_of[c] = lname
                    add_shape(body, lname)
                    walk(body, lname)
                elif t == sim.sceneobject_shape:
                    add_shape(c, parent_link)
                    walk(c, parent_link)
                else:
                    walk(c, parent_link)

        def add_shape(h, lname):
            static = sim.getObjectInt32Param(h, sim.shapeintparam_static)
            resp = sim.getObjectInt32Param(h, sim.shapeintparam_respondable)
            alias = sim.getObjectAlias(h, 1)
            v, idx, _ = sim.getShapeMesh(h)
            fname = f"{prefix}_{alias.split('Amazing_Hand_' + side)[-1].strip('/').replace('/', '__') or 'palm_body'}.stl"
            nt = write_stl(os.path.join(a.meshes, fname), v, idx)
            T = kin.inv(frame_of[lname]) @ mat(sim, h, sim.handle_world)
            entry = {"mesh": fname, "origin": T.tolist(), "triangles": nt, "coppelia": alias,
                     "mask": sim.getObjectInt32Param(h, sim.shapeintparam_respondable_mask) if resp else None}
            if static:
                links[lname]["visual"].append(entry)
            else:
                links[lname]["collision"].append(entry)
                links[lname]["mass"] += sim.getShapeMass(h)
                # visual = la propia forma respondable si el eslabón no tiene otra
                links[lname].setdefault("body", entry)

        add_shape(root, root_name)
        walk(root, root_name)
        T_mount = T_wrist_w @ frame_of[root_name]
        hands[side] = {"wrist_link": wrist_link, "root_link": root_name, "mount": T_mount.tolist(),
                       "links": links, "joints": jnts, "wrist_children": siblings}
        print(f"mano {side}: {len(links)} eslabones, {len(jnts)} juntas; montaje en {wrist_link} "
              f"xyz={np.round(T_mount[:3, 3], 4).tolist()} rpy={np.round(kin.rpy_of(T_mount[:3, :3]), 4).tolist()}")

    return {"robot": a.robot, "T_world_base_footprint": T_wb.tolist(), "alineacion": align,
            "T_sam_base_footprint": (kin.inv(mat(sim, sam, sim.handle_world)) @ T_wb).tolist(),
            "signos": sign, "q_ref": q_ref, "pepper_joints_world": pepper_frames, "base": base, "manos": hands}


if __name__ == "__main__":
    main()
