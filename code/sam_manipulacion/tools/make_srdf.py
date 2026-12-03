#!/usr/bin/env python3
"""Genera el SRDF de SAM a partir del de Pepper (pepper_moveit_config, sin modificarlo) y del URDF de SAM.

    python3 sam_manipulacion/tools/make_srdf.py --pepper-srdf .../pepper_moveit_config/config/pepper.srdf

  - Conserva grupos (brazos, cabeza, pelvis), posturas con nombre y pares sin colisión de Pepper que sigan
    existiendo en SAM (se quitan los de l_gripper/r_gripper, ruedas y sensor táctil de la mano).
  - left_hand / right_hand: las 12 juntas de cada Amazing Hand (en Pepper era una sola, LHand/RHand).
    Posturas de mano: las de config/hand_postures.yaml si existe; si no, «abierta».
  - Sin colisión dentro de cada mano y entre la mano y la muñeca/antebrazo: los dedos se mueven por posturas
    fijas, no los planifica MoveIt (sí se comprueba la mano contra el resto del cuerpo y la escena).
  - Pares extra (base de SAM con el cuerpo, etc.) desde config/srdf_extra_pairs.yaml, que genera
    tools/collision_pairs.py muestreando posturas en move_group.
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pepper-srdf", required=True)
    ap.add_argument("--urdf", default=os.path.join(PKG, "urdf", "sam.urdf"))
    ap.add_argument("--extra", default=os.path.join(PKG, "config", "srdf_extra_pairs.yaml"))
    ap.add_argument("--postures", default=os.path.join(PKG, "config", "hand_postures.yaml"))
    ap.add_argument("--arm-postures", default=os.path.join(PKG, "config", "arm_postures.yaml"))
    ap.add_argument("--out", default=os.path.join(PKG, "config", "sam.srdf"))
    a = ap.parse_args()
    urdf_root = ET.parse(a.urdf).getroot()
    links = {l.get("name") for l in urdf_root.findall("link")}
    with_geom = {l.get("name") for l in urdf_root.findall("link") if l.find("collision") is not None}
    u = kin.Urdf(a.urdf)
    hand_joints = {s: [j for j in u.joints if j.startswith(s) and any(f in j for f in ("Index", "Middle", "Ring", "Thumb"))]
                   for s in "LR"}
    hand_links = {s: sorted(l for l in links if l.startswith(f"{s.lower()}_ah_")) for s in "LR"}

    tree = ET.parse(a.pepper_srdf)
    r = tree.getroot()
    r.set("name", "sam")
    # grupos de mano
    for g in list(r.findall("group")):
        if g.get("name") in ("left_hand", "right_hand"):
            r.remove(g)
    for gs in list(r.findall("group_state")):
        if gs.get("group") in ("left_hand", "right_hand"):
            r.remove(gs)
    for ee in list(r.findall("end_effector")):
        r.remove(ee)
    anchor = list(r).index(r.findall("group")[-1]) + 1
    for k, (s, gname) in enumerate((("L", "left_hand"), ("R", "right_hand"))):
        g = ET.Element("group", name=gname)
        for j in hand_joints[s]:
            ET.SubElement(g, "joint", name=j)
        r.insert(anchor + k, g)
    postures = yaml.safe_load(open(a.postures)) if os.path.exists(a.postures) else {"abierta": {}}
    for s, gname in (("L", "left_hand"), ("R", "right_hand")):
        for pname, vals in postures.items():
            if pname.startswith("_"):
                continue
            gs = ET.SubElement(r, "group_state", name=pname, group=gname)
            vals = vals.get(s, vals) if isinstance(vals, dict) else vals   # por mano (L/R) o común
            for j in hand_joints[s]:
                key = j[1:]  # IndexProx …
                ET.SubElement(gs, "joint", name=j, value=f"{float(vals.get(key, 0.0)):.4f}")
    # posturas de brazo propias de SAM (reemplazan las de Pepper con el mismo nombre)
    arm_post = yaml.safe_load(open(a.arm_postures)) if os.path.exists(a.arm_postures) else {}
    for pname, groups in arm_post.items():
        for gname, vals in groups.items():
            for gs in r.findall("group_state"):
                if gs.get("name") == pname and gs.get("group") in (gname, "both_arms"):
                    for j in gs.findall("joint"):
                        if j.get("name") in vals:
                            j.set("value", f"{float(vals[j.get('name')]):.4f}")
    # pares de Pepper que siguen existiendo
    kept = dropped = 0
    for d in list(r.findall("disable_collisions")):
        if d.get("link1") in links and d.get("link2") in links:
            kept += 1
        else:
            r.remove(d)
            dropped += 1
    have = {frozenset((d.get("link1"), d.get("link2"))) for d in r.findall("disable_collisions")}

    def add(l1, l2, reason):
        k = frozenset((l1, l2))
        if l1 == l2 or k in have or l1 not in with_geom or l2 not in with_geom:
            return 0
        have.add(k)
        ET.SubElement(r, "disable_collisions", link1=l1, link2=l2, reason=reason)
        return 1

    n_hand = 0
    for s, wrist, fore in (("L", "l_wrist", "LForeArm"), ("R", "r_wrist", "RForeArm")):
        hl = hand_links[s]
        for i, l1 in enumerate(hl):
            for l2 in hl[i + 1:]:
                n_hand += add(l1, l2, "Never")   # dedos por posturas, no planificados
            for other in (wrist, fore):
                n_hand += add(l1, other, "Adjacent")
    n_extra = 0
    for path in (a.extra, os.path.join(os.path.dirname(a.extra), "srdf_manual_pairs.yaml")):
        if os.path.exists(path):
            for p in yaml.safe_load(open(path)) or []:
                n_extra += add(p["link1"], p["link2"], p.get("reason", "Default"))
    ET.indent(tree, space="    ")
    with open(a.out, "w") as f:
        f.write('<?xml version="1.0"?>\n<!-- GENERADO por sam_manipulacion/tools/make_srdf.py: no editar a mano. -->\n')
        f.write(ET.tostring(r, encoding="unicode"))
    print(f"escrito {a.out}: pares de Pepper {kept} (quitados {dropped}), mano {n_hand}, extra {n_extra}; "
          f"juntas de mano {len(hand_joints['L'])}+{len(hand_joints['R'])}")


if __name__ == "__main__":
    main()
