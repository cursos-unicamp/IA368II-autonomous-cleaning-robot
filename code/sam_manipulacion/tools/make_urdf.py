#!/usr/bin/env python3
"""Genera el URDF de SAM a partir del URDF de Pepper (sin modificarlo) y de la exportación de la escena.

    xacro $(ros2 pkg prefix pepper_description)/share/pepper_description/urdf/pepper_robot.urdf.xacro > /tmp/pepper.urdf
    python3 sam_manipulacion/tools/make_urdf.py --pepper-urdf /tmp/pepper.urdf

Qué hace (la escena de CoppeliaSim es la referencia; ver config/sam_export.json):
  1. Cadena de Pepper (piernas, torso, cabeza, brazos) con las mallas de Pepper, pero cada junta se lleva a la
     posición y el eje que tiene en la escena: el codo derecho de SAM está girado 7,4° respecto del de Pepper
     (muñeca derecha a 15–19 mm con el URDF de Pepper).
  2. Quita lo que SAM no tiene: la mano de Pepper (LHand/RHand, l_gripper/r_gripper, sensor táctil de la mano)
     y las tres ruedas omnidireccionales. La malla de la base de Pepper (Tibia) se reemplaza por la de SAM.
  3. Monta las Amazing Hand (12 juntas por mano, como en la escena) en l_wrist / r_wrist.
"""
import argparse
import copy
import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

DROP_LINKS = {"l_gripper", "r_gripper", "LHandTouchBack_frame", "RHandTouchBack_frame",
              "WheelFL_link", "WheelFR_link", "WheelB_link"}
NO_GEOMETRY = {"l_wrist", "r_wrist", "Tibia"}   # mallas de Pepper que en SAM son otra cosa
MESH_URI = "package://sam_manipulacion/meshes"
# Bajo carga, la física de CoppeliaSim deja pasar el tope de una junta unos milirradianes (LShoulderRoll medido en
# 0,0055 con límite 0,0087 tras una meta junto al tope) y MoveIt rechaza ese estado inicial (START_STATE_INVALID).
# Los límites de Pepper se abren LIMIT_MARGIN hacia afuera; la escena sigue imponiendo los suyos.
LIMIT_MARGIN = 0.01
HAND_VEL = 3.0                                  # rad/s (servo SCS0009 ≈ 0,1 s/60° → 10 rad/s; conservador)


def origin_el(parent, T, tag="origin"):
    r, p, y = kin.rpy_of(T[:3, :3])
    return ET.SubElement(parent, tag, xyz=kin.fmt(T[:3, 3]), rpy=kin.fmt((r, p, y)))


def mesh_geom(parent, uri):
    g = ET.SubElement(parent, "geometry")
    ET.SubElement(g, "mesh", filename=uri)


def rot_between(a, b):
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 / (1 + c))


def box_inertia(m, half):
    x, y, z = (2 * np.asarray(half)) ** 2
    return m * (y + z) / 12, m * (x + z) / 12, m * (x + y) / 12


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pepper-urdf", required=True)
    ap.add_argument("--export", default=os.path.join(PKG, "config", "sam_export.json"))
    ap.add_argument("--out", default=os.path.join(PKG, "urdf", "sam.urdf"))
    a = ap.parse_args()
    ex = json.load(open(a.export))
    T_wb = np.array(ex["T_world_base_footprint"])
    T_bw = kin.inv(T_wb)
    cop = {n: T_bw @ np.array(T) for n, T in ex["pepper_joints_world"].items()}  # en base_footprint

    tree = ET.parse(a.pepper_urdf)
    root = tree.getroot()
    root.set("name", "sam")
    pep = kin.Urdf(a.pepper_urdf)

    # --- 2. quitar lo que SAM no tiene -----------------------------------------------------------------
    for j in list(root.findall("joint")):
        if j.find("child").get("link") in DROP_LINKS:
            root.remove(j)
    for l in list(root.findall("link")):
        if l.get("name") in DROP_LINKS:
            root.remove(l)
        elif l.get("name") in NO_GEOMETRY:
            for c in list(l):
                if c.tag in ("visual", "collision"):
                    l.remove(c)

    # --- 1. juntas de Pepper en la posición y eje de la escena ------------------------------------------
    joints = {j.get("name"): j for j in root.findall("joint")}
    by_child = {j.find("child").get("link"): j for j in joints.values()}
    # Marcos nuevos de cada eslabón en la postura de la escena (q_ref: ShoulderRoll/ElbowRoll en su límite de
    # 0,5°), en base_footprint. El origen de una junta no depende de q, así que se puede calcular en q_ref.
    q_ref = ex["q_ref"]
    T_link = {"base_footprint": np.eye(4)}
    order, pending = [], ["base_footprint"]
    while pending:
        p = pending.pop(0)
        for j in joints.values():
            if j.find("parent").get("link") == p:
                order.append(j)
                pending.append(j.find("child").get("link"))
    changes = []
    for j in order:
        n = j.get("name")
        par = j.find("parent").get("link")
        old = pep.joints[n]["T"]
        guess = T_link[par] @ old
        qj = (kin.tf(kin.axis_angle(pep.joints[n]["axis"], q_ref.get(n, 0.0)))
              if pep.joints[n]["type"] in ("revolute", "continuous") else np.eye(4))
        if n in cop:
            axis = np.asarray(pep.joints[n]["axis"], float)
            sgn = ex["signos"].get(n, 1)
            Rn = rot_between(guess[:3, :3] @ axis, sgn * cop[n][:3, 2]) @ guess[:3, :3]
            new = kin.tf(Rn, cop[n][:3, 3])
            o = kin.inv(T_link[par]) @ new
            j.remove(j.find("origin"))
            el = origin_el(j, o)
            j.remove(el)
            j.insert(2, el)
            changes.append((n, 1000 * float(np.linalg.norm(new[:3, 3] - guess[:3, 3])),
                            float(np.degrees(np.arccos(np.clip((np.trace(Rn.T @ guess[:3, :3]) - 1) / 2, -1, 1))))))
            T_link[j.find("child").get("link")] = new @ qj
        else:
            T_link[j.find("child").get("link")] = guess @ qj
    for j in joints.values():
        lim = j.find("limit")
        if j.get("type") == "revolute" and lim is not None:
            lim.set("lower", f"{float(lim.get('lower')) - LIMIT_MARGIN:.6f}")
            lim.set("upper", f"{float(lim.get('upper')) + LIMIT_MARGIN:.6f}")
    print("juntas corregidas a la escena (desplazamiento mm, giro °):")
    for n, d, g in changes:
        if d > 0.05 or g > 0.05:
            print(f"   {n:16s} {d:6.2f} mm {g:6.2f}°")

    # --- base de SAM en base_footprint ------------------------------------------------------------------
    bf = [l for l in root.findall("link") if l.get("name") == "base_footprint"][0]
    for kind in ("visual", "collision"):
        for e in ex["base"][kind]:
            el = ET.SubElement(bf, kind)
            origin_el(el, np.array(e["origin"]))
            mesh_geom(el, f"{MESH_URI}/sam_base/{e['mesh']}")

    # --- 3. Amazing Hand -------------------------------------------------------------------------------
    for side, h in ex["manos"].items():
        wrist = h["wrist_link"]
        T_w_root = T_wb @ pep.fk_link(wrist, q_ref) @ np.array(h["mount"])     # palma en el mundo (escena)
        mount = kin.inv(T_link[wrist]) @ T_bw @ T_w_root
        jm = ET.SubElement(root, "joint", name=f"{side[0]}AmazingHandMount", type="fixed")
        ET.SubElement(jm, "parent", link=wrist)
        ET.SubElement(jm, "child", link=h["root_link"])
        origin_el(jm, mount)
        for lname, L in h["links"].items():
            le = ET.SubElement(root, "link", name=lname)
            m = max(L["mass"], 1e-3)
            ine = ET.SubElement(le, "inertial")
            ET.SubElement(ine, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ine, "mass", value=f"{m:.4f}")
            ixx, iyy, izz = box_inertia(m, (0.012, 0.012, 0.022))
            ET.SubElement(ine, "inertia", ixx=f"{ixx:.3e}", iyy=f"{iyy:.3e}", izz=f"{izz:.3e}", ixy="0", ixz="0", iyz="0")
            for e in L["visual"]:   # los eslabones *_base (cubos auxiliares de 6 mm) no tienen visual
                el = ET.SubElement(le, "visual")
                origin_el(el, np.array(e["origin"]))
                mesh_geom(el, f"{MESH_URI}/amazing_hand/{e['mesh']}")
            for e in L["collision"]:
                if e["triangles"] <= 12 * 12 and "proximal_up" in e["mesh"]:
                    continue  # cubos auxiliares de 6 mm: no aportan a la colisión
                el = ET.SubElement(le, "collision")
                origin_el(el, np.array(e["origin"]))
                mesh_geom(el, f"{MESH_URI}/amazing_hand/{e['mesh']}")
        for J in h["joints"]:
            je = ET.SubElement(root, "joint", name=J["name"], type="revolute")
            ET.SubElement(je, "parent", link=J["parent"])
            ET.SubElement(je, "child", link=J["child"])
            origin_el(je, np.array(J["origin"]))
            ET.SubElement(je, "axis", xyz="0 0 1")
            ET.SubElement(je, "limit", lower=f"{J['lower']:.5f}", upper=f"{J['upper']:.5f}",
                          effort=f"{J['effort']:.3f}", velocity=f"{HAND_VEL}")

    # --- cámaras (config/cameras.yaml): marco «cuerpo» + marco óptico ------------------------------------
    cams = os.path.join(PKG, "config", "cameras.yaml")
    if os.path.exists(cams):
        import yaml
        for name, c in (yaml.safe_load(open(cams)) or {}).get("cameras", {}).items():
            frame = c["frame"]
            optical = frame.replace("_frame", "") + "_optical_frame"
            for parent, child, xyz, rpy in ((c["parent"], frame, c["xyz"], c["rpy"]),
                                            (frame, optical, [0, 0, 0], [-1.57079632679, 0, -1.57079632679])):
                ET.SubElement(root, "link", name=child)
                j = ET.SubElement(root, "joint", name=f"{child}_fixedjoint", type="fixed")
                ET.SubElement(j, "parent", link=parent)
                ET.SubElement(j, "child", link=child)
                ET.SubElement(j, "origin", xyz=kin.fmt(xyz), rpy=kin.fmt(rpy))
            print(f"cámara {name}: {frame} en {c['parent']}")

    # --- 5. colisión del cuerpo con las formas de SAM (tools/export_body.py), no las de Pepper -------------------
    body = os.path.join(os.path.dirname(a.export), "sam_body.json")
    if os.path.exists(body):
        bj = json.load(open(body))
        for l in root.findall("link"):
            if l.get("name") in bj:
                for c in list(l):
                    if c.tag == "collision":
                        l.remove(c)
                el = ET.SubElement(l, "collision")
                origin_el(el, np.eye(4))
                mesh_geom(el, f"{MESH_URI}/sam_body/{bj[l.get('name')]['mesh']}")
        print(f"colisión de SAM en {len(bj)} eslabones del cuerpo (sam_body.json)")
    ET.indent(tree, space="  ")
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        f.write('<?xml version="1.0"?>\n<!-- GENERADO por sam_manipulacion/tools/make_urdf.py: no editar a mano. -->\n')
        f.write(ET.tostring(root, encoding="unicode"))
    u = kin.Urdf(a.out)
    nrev = sum(1 for j in u.joints.values() if j["type"] == "revolute")
    print(f"escrito {a.out}: {len(root.findall('link'))} eslabones, {nrev} juntas revolutas, raíz {u.root}")


if __name__ == "__main__":
    main()
