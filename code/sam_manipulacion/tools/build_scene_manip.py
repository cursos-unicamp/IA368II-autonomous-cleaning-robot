#!/usr/bin/env python3
"""Escena mínima de manipulación con SAM (mientras no esté la casa de Kevin): piso + SAM con base fija.

Entradas sin modificar: SAM.ttm (si no existe, se extrae de "LCA refroma5.ttt", igual que
sam_coppelia/tools/build_scene.py). Necesita un CoppeliaSim 4.10 abierto con el ZMQ remote API en --port.

    python3 sam_manipulacion/tools/build_scene_manip.py --lca "/ruta/LCA refroma5.ttt"

Cambios respecto del modelo del profesor (los mismos que hace Kevin en la casa, salvo el 4):
  1. Script principal de /Sam eliminado: ponía las ruedas a 0 y abría el remote API antiguo en el puerto
     23000, el mismo del ZMQ (con él la simulación se cuelga al arrancar).
  2. Script de la cara (/Sam/Face) eliminado: usa `dir /b` de Windows.
  3. Script de la cámara de la cara eliminado: movía HeadYaw/HeadPitch hacia sus propios objetivos en cada paso
     y peleaba con el controlador de la cabeza. La imagen la publica el puente.
  4. Base fija (forma raíz estática): sólo manipulación; la navegación es de Kevin. --base-libre la deja dinámica.
  5. Ultrasonidos con manejo explícito (no se usan y cuestan tiempo).
  7. Motor de física MuJoCo (--motor bullet para el de la escena original). Con Bullet las juntas son
     restricciones blandas: con la mano (0,7 kg) en voladizo la cadena cede y la muñeca queda hasta 5,7 mm y 1,4°
     fuera de donde dicen sus ángulos; la cámara del puño veía la mesa 6–14 mm más alta. Con MuJoCo, 0,00 mm.
  8. Con MuJoCo, SAM sin choques internos (ver el comentario en main).
  6. Mesa (losa de 0,34 × 0,70 m, superficie a 0,70 m) y caja de 5 cm como en Gazebo, y las cámaras de
     config/cameras.yaml (add_cameras.py). Necesita el URDF ya generado (make_urdf.py).
"""
import argparse
import json
import os
import sys

import numpy as np

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# Mesa y caja de prueba de la manipulación en Gazebo (tools/objetos/escena.py y pick_place.py), en base_footprint
TABLE_TOP = 0.70
TABLE = {"size": (0.34, 0.70, 0.03), "pos": (0.36, 0.0, TABLE_TOP - 0.015)}
BOX = {"size": 0.05, "pos": (0.30, 0.12), "mass": 0.05}
PROJ = os.path.dirname(PKG)
REMOVE_SCRIPTS = ("/Sam", "/Sam/Face", "/Sam/SAM_Face_Tracking_Camera")


def remove_script(sim, obj_path):
    try:
        obj = sim.getObject(obj_path)
    except Exception:
        return False
    # script asociado (estilo antiguo) u objeto script hijo
    try:
        h = sim.getScript(sim.scripttype_simulation, obj)
    except Exception:
        h = -1
    if h != -1 and h != obj:
        try:
            sim.removeScript(h)
        except Exception:
            sim.removeObjects([h])
        return True
    for c in sim.getObjectsInTree(obj, sim.sceneobject_script, 3):
        sim.removeObjects([c])
        return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--sam", default=os.path.join(PROJ, "SAM.ttm"))
    ap.add_argument("--lca", default=os.path.join(PROJ, "LCA refroma5.ttt"))
    ap.add_argument("--out", default=os.path.join(PKG, "scenes", "sam_manip.ttt"))
    ap.add_argument("--base-libre", action="store_true")
    ap.add_argument("--motor", choices=["mujoco", "bullet"], default="mujoco",
                    help="motor de física (mujoco: la cadena del brazo no se deforma; con Bullet la muñeca cede "
                         "hasta 5,7 mm y 1,4° bajo el peso de la mano)")
    a = ap.parse_args()
    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
    if not os.path.exists(a.sam):
        print("extrayendo /Sam de", a.lca)
        sim.loadScene(os.path.abspath(a.lca))
        sim.saveModel(sim.getObject("/Sam"), os.path.abspath(a.sam))
        sim.closeScene()
    sim.closeScene()  # escena nueva vacía
    if not sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_shape):
        floor = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [10, 10, 0.1])
        sim.setObjectPosition(floor, sim.handle_world, [0, 0, -0.05])
        sim.setObjectAlias(floor, "piso")
        sim.setObjectInt32Param(floor, sim.shapeintparam_respondable, 1)
        sim.setShapeColor(floor, None, sim.colorcomponent_ambient_diffuse, [0.6, 0.6, 0.6])
    sim.setInt32Param(sim.intparam_dynamic_engine, sim.physics_mujoco if a.motor == "mujoco" else sim.physics_bullet)
    print("motor de física:", a.motor)
    sam = sim.loadModel(os.path.abspath(a.sam))
    if a.motor == "mujoco":
        # Sin choques internos de SAM (byte local de la máscara a 0; el global sigue: choca con la mesa y los
        # objetos). MuJoCo usa la envolvente convexa de cada malla: la de la palma se superpone con las falanges y
        # el contacto permanente hacía saltar los dedos 20–75° y el brazo hasta 40° en 0,2 s. Los choques del robot
        # consigo mismo los evita MoveIt (SRDF); entre dedos, las posturas de la mano.
        n = 0
        for h in sim.getObjectsInTree(sam, sim.sceneobject_shape):
            if sim.getObjectInt32Param(h, sim.shapeintparam_respondable):
                m = sim.getObjectInt32Param(h, sim.shapeintparam_respondable_mask)
                sim.setObjectInt32Param(h, sim.shapeintparam_respondable_mask, m & 0xff00)
                n += 1
        print(f"{n} formas de SAM sin choque interno")
    z = sim.getObjectPosition(sam, sim.handle_world)[2]
    sim.setObjectPosition(sam, sim.handle_world, [0, 0, z])
    sim.setObjectOrientation(sam, sim.handle_world, [0, 0, 0])
    for p in REMOVE_SCRIPTS:
        print(f"script de {p}: {'eliminado' if remove_script(sim, p) else 'no encontrado'}")
    n = 0
    for h in sim.getObjectsInTree(sam, sim.sceneobject_proximitysensor):
        sim.setExplicitHandling(h, 1)
        n += 1
    print(f"{n} ultrasonidos con manejo explícito")
    if not a.base_libre:
        sim.setObjectInt32Param(sam, sim.shapeintparam_static, 1)
        sim.resetDynamicObject(sam)
        print("base fija")
    # brazos abajo ANTES de la mesa y la caja (como en Gazebo: si no, el primer movimiento las barre)
    import yaml
    rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
    J = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
    for q in rest.values():
        for n, v in q.items():
            sim.setJointPosition(J[n], float(v))
            sim.setJointTargetPosition(J[n], float(v))
    print("brazos en arms_down de SAM")
    # mesa (losa estática) y caja de 5 cm, en base_footprint (como en Gazebo)
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    M = np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
    T_w_bf = M @ np.array(ex["T_sam_base_footprint"])

    def at(p):
        return (T_w_bf @ np.array([p[0], p[1], p[2], 1.0]))[:3].tolist()
    yaw = float(np.arctan2(T_w_bf[1, 0], T_w_bf[0, 0]))
    table = sim.createPrimitiveShape(sim.primitiveshape_cuboid, list(TABLE["size"]))
    sim.setObjectAlias(table, "mesa")
    sim.setObjectPosition(table, sim.handle_world, at(TABLE["pos"]))
    sim.setObjectOrientation(table, sim.handle_world, [0, 0, yaw])
    sim.setObjectInt32Param(table, sim.shapeintparam_respondable, 1)
    sim.setShapeColor(table, None, sim.colorcomponent_ambient_diffuse, [0.55, 0.4, 0.25])
    A = BOX["size"]
    box = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [A, A, A])
    sim.setObjectAlias(box, "caja")
    sim.setObjectPosition(box, sim.handle_world, at((BOX["pos"][0], BOX["pos"][1], TABLE_TOP + A / 2 + 0.001)))
    sim.setObjectOrientation(box, sim.handle_world, [0, 0, yaw])
    sim.setObjectInt32Param(box, sim.shapeintparam_static, 0)
    sim.setObjectInt32Param(box, sim.shapeintparam_respondable, 1)
    sim.setShapeMass(box, BOX["mass"])
    sim.setShapeColor(box, None, sim.colorcomponent_ambient_diffuse, [0.85, 0.2, 0.2])
    print("mesa y caja de prueba")
    import add_cameras
    add_cameras.add(sim, os.path.join(PKG, "config", "cameras.yaml"), os.path.join(PKG, "urdf", "sam.urdf"),
                    os.path.join(PKG, "config", "sam_export.json"))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    sim.saveScene(os.path.abspath(a.out))
    print("escena guardada:", os.path.abspath(a.out))


if __name__ == "__main__":
    main()
