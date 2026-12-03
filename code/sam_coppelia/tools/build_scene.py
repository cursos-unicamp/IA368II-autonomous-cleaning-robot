#!/usr/bin/env python3
"""Arma la escena de la casa con SAM y personas a partir de los archivos del profesor.

Entradas (sin modificarlas): scene_house.zip (la casa) y SAM.ttm (el robot SAM, sacado de
"LCA refroma5.ttt"; si no existe, se extrae de esa escena). Salida: una escena .ttt nueva.

Necesita un CoppeliaSim 4.10 abierto CON interfaz (sin ella, la escena con SAM se queda parada) y el
ZMQ remote API en --port. Correr con el Python que tiene coppeliasim-zmqremoteapi-client:

    ~/.venvs/yolo_pf/bin/python -I sam_coppelia/tools/build_scene.py --port 23010

Qué cambia respecto a los originales (todo medido el 2026-11-24, ver sam_coppelia/README.md):
  1. Paredes y puertas de la casa respondables (antes sólo 4 muebles: SAM atravesaba las paredes).
  2. Los 16 ultrasonidos de SAM con manejo explícito (contra las mallas de la casa dejaban la
     simulación a 0.025x del tiempo real; ningún script los usaba).
  3. Script de la cámara: publisherTreatUInt8ArrayAsString (sin eso, 0.13x del tiempo real).
  4. El script principal de SAM (ruedas a 0 en cada paso + remote API antiguo en el puerto 23000)
     se reemplaza por coppelia/sam_ros2.lua (cmd_vel, odometría, láser, TF).
  5. Personas quietas (Standing Bill) y que caminan (Bill on path) según config/house.yaml.
  6. Base de carga (config/dock.yaml) y el script coppelia/dirt_view.lua que dibuja el piso sucio
     (tarea 6). Con --only-cleaning sólo se ponen/actualizan estos dos en la escena ya generada.
"""
import argparse
import time
import math
import os
import tempfile
import zipfile

import yaml
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJ = os.path.dirname(PKG)
PEOPLE = os.path.expanduser("~/CoppeliaSim/models/people")


def script_text(sim, h):
    t = sim.getObjectStringParam(h, sim.scriptstringparam_text)
    return t.decode() if isinstance(t, bytes) else t


def scripts_in(sim, root):
    """Scripts (objetos script) dentro del árbol de un modelo, con su alias completo."""
    return [(h, sim.getObjectAlias(h, 2)) for h in sim.getObjectsInTree(root, sim.sceneobject_script)]


def extract_sam(sim, lca, out):
    print("extrayendo /Sam de", lca)
    sim.loadScene(lca)
    sim.saveModel(sim.getObject("/Sam"), out)
    sim.closeScene()


def fix_house(sim):
    house = sim.getObject("/house")
    shapes = [sim.getObject("/house/walls")] + [
        h for h in sim.getObjectsInTree(house, sim.object_shape_type) if sim.getObjectAlias(h, 1).endswith("/door")]
    for h in shapes:
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
        sim.resetDynamicObject(h)
    print(f"casa: {len(shapes)} formas respondables (paredes y puertas)")


def patch_camera(sim, sam):
    """Parches del script de la cámara de la cabeza del profesor (idempotente: lo ya parcheado se salta)."""
    cam = [h for h, a in scripts_in(sim, sam) if a.endswith("SAM_Face_Tracking_Camera/script")]
    if not cam:
        print("SAM: AVISO, no encontré el script de la cámara")
        return
    code = script_text(sim, cam[0])
    patches = [
        # uint8[] como string: sin esto simROS2 convierte la imagen a una tabla de Lua (0.13× tiempo real)
        ("        '/sam/camera/image_raw', 'sensor_msgs/msg/Image')",
         "        '/sam/camera/image_raw', 'sensor_msgs/msg/Image')"
         "\n    -- (IA368) uint8[] como string: sin esto simROS2 usa una tabla lenta"
         "\n    simROS2.publisherTreatUInt8ArrayAsString(imgPub)"),
        # La cámara está montada girada 180° sobre su eje (su +y apunta al suelo): en 4.10 la imagen
        # cruda ya sale derecha pero con izquierda y derecha cambiadas. El volteo de filas del script
        # la dejaba boca abajo (y espejada). Lo correcto es el espejo horizontal (opción 2).
        ("""    local rowSize = resX * 3
    local rows = {}
    for y = 0, resY - 1 do
        rows[resY - y] = string.sub(imgBytes, y * rowSize + 1, (y + 1) * rowSize)
    end
    local flipped = table.concat(rows)""",
         "    -- (IA368) cámara montada girada 180°: espejo horizontal (antes volteaba filas: boca abajo)\n"
         "    local flipped = sim.transformImage(imgBytes, {resX, resY}, 2)"),
        # sello con el tiempo de la simulación (como el resto de tópicos de SAM), no el del sistema
        ("stamp=simROS2.getTime()", "stamp=simROS2.timeFromFloat(sim.getSimulationTime())"),
        # El motor de física a veces suma vueltas enteras a la posición de HeadYaw (visto: -10.49 rad
        # con la cabeza en +2.07, contra su tope; rango ±2.09). El script empujaba hacia el objetivo
        # en ese marco desplazado (contra el tope: cabeza trabada) y publicaba un rumbo falso. Se
        # trabaja con el ángulo reducido a (-π, π] y se manda el objetivo como incremento.
        ("""    local cy = sim.getJointPosition(yawJoint)
    local cp = sim.getJointPosition(pitchJoint)
    sim.setJointTargetPosition(yawJoint,   cy + (targetYaw   - cy) * 0.1)
    sim.setJointTargetPosition(pitchJoint, cp + (targetPitch - cp) * 0.1)""",
         """    local cy = sim.getJointPosition(yawJoint)
    local cp = sim.getJointPosition(pitchJoint)
    -- (IA368) ángulo reducido: el motor a veces suma vueltas enteras a HeadYaw
    sim.setJointTargetPosition(yawJoint,   cy + (targetYaw   - wrapAngle(cy)) * 0.1)
    sim.setJointTargetPosition(pitchJoint, cp + (targetPitch - wrapAngle(cp)) * 0.1)"""),
        ("    simROS2.publish(jointYawPub,   { data = sim.getJointPosition(yawJoint) })\n"
         "    simROS2.publish(jointPitchPub, { data = sim.getJointPosition(pitchJoint) })",
         "    simROS2.publish(jointYawPub,   { data = wrapAngle(sim.getJointPosition(yawJoint)) })\n"
         "    simROS2.publish(jointPitchPub, { data = wrapAngle(sim.getJointPosition(pitchJoint)) })"),
        # La cabeza tiene dos dueños: este script (/pepper/head/yaw|pitch: app, visitor_approach) y el
        # Head_controller del puente de manipulación (sam_bridge de Ervin, detector). Antes el script fijaba el
        # objetivo de las juntas en CADA paso y anulaba al puente. Ahora sólo mueve la cabeza durante 3 s de
        # simulación después de la última orden por /pepper/head/*; fuera de eso no toca las juntas.
        ("    targetYaw = math.max(YAW_MIN, math.min(YAW_MAX, msg.data))\n",
         "    targetYaw = math.max(YAW_MIN, math.min(YAW_MAX, msg.data))\n"
         "    lastHeadCmd = sim.getSimulationTime()   -- (IA368) cabeza compartida con el puente\n"),
        ("    targetPitch = math.max(PITCH_MIN, math.min(PITCH_MAX, msg.data))\n",
         "    targetPitch = math.max(PITCH_MIN, math.min(PITCH_MAX, msg.data))\n"
         "    lastHeadCmd = sim.getSimulationTime()   -- (IA368) cabeza compartida con el puente\n"),
        ("""    -- (IA368) ángulo reducido: el motor a veces suma vueltas enteras a HeadYaw
    sim.setJointTargetPosition(yawJoint,   cy + (targetYaw   - wrapAngle(cy)) * 0.1)
    sim.setJointTargetPosition(pitchJoint, cp + (targetPitch - wrapAngle(cp)) * 0.1)""",
         """    -- (IA368) sólo hasta 3 s después de la última orden: si no, la cabeza es del puente de manipulación
    if sim.getSimulationTime() - (lastHeadCmd or -1e9) > 3.0 then return end
    -- (IA368) ángulo reducido: el motor a veces suma vueltas enteras a HeadYaw
    sim.setJointTargetPosition(yawJoint,   cy + (targetYaw   - wrapAngle(cy)) * 0.1)
    sim.setJointTargetPosition(pitchJoint, cp + (targetPitch - wrapAngle(cp)) * 0.1)"""),
        # La ventana «Camara SAM» (simUI) recibía la misma imagen que ROS (fila de arriba primero) y se veía boca
        # abajo: simUI dibuja la primera fila abajo. Se le pasa volteada en vertical (opción 4) (2026-11-30).
        ("simUI.setImageData(ui, 1, flipped, resX, resY)",
         "simUI.setImageData(ui, 1, sim.transformImage(flipped, {resX, resY}, 4), resX, resY)   -- (IA368) simUI: abajo arriba"),
        ("function sysCall_actuation()",
         "-- (IA368) ángulo en (-pi, pi]\n"
         "function wrapAngle(a)\n    return math.atan(math.sin(a), math.cos(a))\nend\n\n"
         "function sysCall_actuation()"),
    ]
    for a, b in patches:
        if b in code:
            continue                       # ya parcheado
        if a in code:
            code = code.replace(a, b)
        else:
            print("SAM: AVISO, no encontré en el script de la cámara:", a.splitlines()[0])
    sim.setObjectStringParam(cam[0], sim.scriptstringparam_text, code)
    print("SAM: cámara parcheada (string, espejo horizontal, tiempo de simulación, HeadYaw reducido)")


def patch_face(sim, sam):
    """El script de la cara del profesor (/Sam/.../Face) anima la pantalla con imágenes de
    `<escena>/_face animation/<emoción>/*.jpg` que no vienen con los archivos, y las cuenta con
    `io.popen('dir "..." /b')` (Windows): en Linux no encuentra nada y lanza un proceso del sistema en
    CADA paso de la simulación (y un print por paso). Se cambia por un script vacío: la cara queda fija."""
    for o in sim.getObjectsInTree(sam, sim.handle_all, 0):
        if sim.getObjectAlias(o) != "Face":
            continue
        try:
            h = sim.getScript(sim.scripttype_simulation, o)
        except Exception:
            h = -1
        if h == -1:
            continue
        code = sim.getScriptStringParam(h, sim.scriptstringparam_text)
        if "io.popen" in code:
            sim.setScriptStringParam(h, sim.scriptstringparam_text,
                                     "-- (IA368) animación de la cara desactivada: usaba `dir /b` de Windows en cada\n"
                                     "-- paso y sus imágenes (_face animation/) no vienen con la escena.\n"
                                     "function sysCall_init()\nend\n")
            print("SAM: script de la cara desactivado (dir de Windows en cada paso)")
        return
    print("SAM: AVISO, no encontré el script de la cara")


def setup_sam(sim, sam_ttm, start):
    sam = sim.loadModel(sam_ttm)
    z = sim.getObjectPosition(sam, sim.handle_world)[2]
    sim.setObjectPosition(sam, sim.handle_world, [start[0], start[1], z])
    sim.setObjectOrientation(sam, sim.handle_world, [0, 0, math.radians(start[2])])

    n = 0
    for h in sim.getObjectsInTree(sam, sim.object_proximitysensor_type):
        sim.setExplicitHandling(h, 1)
        n += 1
    print(f"SAM: {n} ultrasonidos con manejo explícito")

    patch_camera(sim, sam)
    patch_face(sim, sam)

    # script principal del profesor (asociado al objeto /Sam) → el nuestro
    try:
        old = sim.getScript(sim.scripttype_simulation, sam)
    except Exception:
        old = -1
    if old != -1 and old != sam:
        try:
            sim.removeScript(old)          # script antiguo asociado al objeto
        except Exception:
            sim.removeObjects([old])       # objeto script
    code = open(os.path.join(PKG, "coppelia", "sam_ros2.lua"), encoding="utf-8").read()
    h = sim.createScript(sim.scripttype_simulation, code)
    sim.setObjectAlias(h, "sam_ros2")
    sim.setObjectParent(h, sam, False)
    print("SAM: script sam_ros2.lua instalado")
    return sam


def add_static(sim, p):
    """De pie (Standing Bill) o, con `sitting: true`, sentada (Sitting Bill: el origen está junto a los pies, el
    torso 0.40 m detrás y los muslos a ~0.46 m; `z` baja el modelo hasta el asiento)."""
    m = sim.loadModel(os.path.join(PEOPLE, "Sitting Bill.ttm" if p.get("sitting") else "Standing Bill.ttm"))
    if p.get("lying"):
        # echada boca arriba (Standing Bill tumbado): `yaw` = hacia dónde queda la cabeza, (x, y) los pies y `z` la
        # altura del origen (pies; la espalda queda ~0.15 m más abajo). Ejes del modelo: x = adelante (la cara),
        # z = de los pies a la cabeza → z del modelo hacia la cabeza, x hacia arriba.
        h = (math.cos(math.radians(p["yaw"])), math.sin(math.radians(p["yaw"])))
        X, Z = (0.0, 0.0, 1.0), (h[0], h[1], 0.0)
        Y = (Z[1] * X[2] - Z[2] * X[1], Z[2] * X[0] - Z[0] * X[2], Z[0] * X[1] - Z[1] * X[0])
        sim.setObjectMatrix(m, sim.handle_world, [X[0], Y[0], Z[0], p["x"], X[1], Y[1], Z[1], p["y"],
                                                  X[2], Y[2], Z[2], p["z"]])
        sim.setObjectAlias(m, f"persona_quieta_{p['name']}")
        return
    z = sim.getObjectPosition(m, sim.handle_world)[2] + p.get("z", 0.0)
    sim.setObjectPosition(m, sim.handle_world, [p["x"], p["y"], z])
    sim.setObjectOrientation(m, sim.handle_world, [0, 0, math.radians(p["yaw"])])
    sim.setObjectAlias(m, f"persona_quieta_{p['name']}")


def add_walking(sim, p):
    m = sim.loadModel(os.path.join(PEOPLE, "Bill on path.ttm"))
    sim.setObjectAlias(m, f"persona_camina_{p['name']}")
    old = sim.getObject("./path", {"proxy": m})
    sim.removeModel(old)
    pts = []
    for x, y in p["path"]:
        pts += [x, y, 0.0, 0.0, 0.0, 0.0, 1.0]
    path = sim.createPath(pts, 0, 100, 1.0)
    sim.setObjectAlias(path, "path")
    sim.setObjectParent(path, m, True)
    # puntos de pausa del modelo sobre la ruta
    for k, idx in enumerate(p.get("pauses", [])[:2]):
        pp = sim.getObject(f"./pausePoint[{k}]", {"proxy": m})
        x, y = p["path"][idx]
        sim.setObjectPosition(pp, sim.handle_world, [x, y, sim.getObjectPosition(pp, sim.handle_world)[2]])
    # el cuerpo empieza en el primer punto
    body = sim.getObject("./Bill", {"proxy": m})
    zb = sim.getObjectPosition(body, sim.handle_world)[2]
    x0, y0 = p["path"][0]
    sim.setObjectPosition(body, sim.handle_world, [x0, y0, zb])
    # Que no empuje: el modelo mueve el cuerpo a la fuerza (cinemático) y, si es respondable, arrastra a SAM
    # (en la primera prueba de Nav2 lo desplazó 1.7 m y AMCL se perdió). El láser lo sigue viendo igual.
    for h in sim.getObjectsInTree(m, sim.sceneobject_shape):
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    # velocidad
    for h, a in scripts_in(sim, m):
        code = script_text(sim, h)
        if "velocity=1" in code:
            sim.setObjectStringParam(h, sim.scriptstringparam_text, code.replace("velocity=1", f"velocity={p['speed']}", 1))


def add_cleaning(sim, dock_yaml):
    """Base de carga (caja azul pegada a la pared, respondable: el láser la ve) con la placa de los
    contactos, y el script del piso sucio. Si ya estaban (escena regenerada a medias), los reemplaza."""
    for path in ("/base_de_carga", "/dirt_view"):
        try:
            sim.removeObjects([sim.getObject(path)])
        except Exception:
            pass
    cfg = yaml.safe_load(open(dock_yaml, encoding="utf-8"))["dock"]
    cx, cy = cfg["contact"]
    f = math.radians(cfg.get("facing_deg", 0.0))
    depth, width, height = cfg.get("size", [0.22, 0.5, 0.3])
    body = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [depth, width, height], 0)
    sim.setObjectPosition(body, sim.handle_world,
                          [cx - depth / 2 * math.cos(f), cy - depth / 2 * math.sin(f), height / 2])
    sim.setObjectOrientation(body, sim.handle_world, [0, 0, f])
    sim.setShapeColor(body, None, sim.colorcomponent_ambient_diffuse, [0.1, 0.45, 0.85])
    sim.setObjectInt32Param(body, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(body, sim.shapeintparam_respondable, 1)
    sim.setObjectAlias(body, "base_de_carga")
    plate = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.01, 0.30, 0.06], 0)
    sim.setObjectParent(plate, body, False)
    sim.setObjectPosition(plate, body, [depth / 2 + 0.005, 0, 0.12 - height / 2])
    sim.setObjectOrientation(plate, body, [0, 0, 0])
    sim.setShapeColor(plate, None, sim.colorcomponent_ambient_diffuse, [0.95, 0.75, 0.1])
    sim.setObjectInt32Param(plate, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(plate, sim.shapeintparam_respondable, 0)
    sim.setObjectAlias(plate, "contactos")
    sim.resetDynamicObject(body)
    code = open(os.path.join(PKG, "coppelia", "dirt_view.lua"), encoding="utf-8").read()
    h = sim.createScript(sim.scripttype_simulation, code)
    sim.setObjectAlias(h, "dirt_view")
    print(f"base de carga en ({cx}, {cy}) mirando a {cfg.get('facing_deg', 0)}°; script dirt_view instalado")


def _manip_modules():
    """build_house_manip (PLACES, OBJECTS, BIN, place_frame, make_object, bin_parts) y add_cameras de Ervin: se
    importan, no se copian."""
    import sys
    tools = os.path.join(PROJ, "sam_manipulacion", "tools")
    for p in (tools, os.path.join(PROJ, "sam_manipulacion")):
        if p not in sys.path:
            sys.path.insert(0, p)
    import build_house_manip as BH
    import add_cameras as AC
    return BH, AC


def _static_box(sim, alias, size, pos, rgb=None, respondable=True, visible=True):
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, list(size))
    sim.setObjectAlias(h, alias)
    sim.setObjectPosition(h, sim.handle_world, list(pos))
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1 if respondable else 0)
    if rgb:
        sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, rgb)
    if not visible:
        sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 0)   # ni cámaras, ni láser, ni la vista
    return h


def add_manipulation(sim, cfg, sam, with_objects=True):
    """Lo que necesita la manipulación de Ervin en la casa integrada (config/house.yaml: physics, manipulation,
    bins), con los valores de sam_manipulacion/tools/build_house_manip.py:
      - Bullet con más iteraciones del solver;
      - muebles como en docs/modificaciones_escenario.md (silla quitada, cojín del sofá, cama sobre 4 cubos) y
        la caja «superficie» de cada lugar (invisible; con colisión si el mueble no es respondable);
      - brazos de SAM en reposo (arms_down) y las cámaras de config/cameras.yaml (cam_depth_cerca, muñecas);
      - objetos para traer y los 3 basureros (uno por habitación).
    La base de SAM queda DINÁMICA (la navegación la necesita así); fijarla al manipular es cosa del comportamiento."""
    BH, AC = _manip_modules()
    import numpy as np
    phys = cfg.get("physics", {})
    if phys.get("bullet_iterations"):
        sim.setInt32Param(sim.intparam_dynamic_engine, sim.physics_bullet)
        sim.setEngineInt32Param(sim.bullet_global_constraintsolvingiterations, -1, int(phys["bullet_iterations"]))
        print(f"física: Bullet, {sim.getEngineInt32Param(sim.bullet_global_constraintsolvingiterations, -1)} iteraciones")
    for mv in cfg.get("move_furniture", []):     # muebles corridos (house.yaml explica por qué)
        h = sim.getObject(mv["path"])
        p = sim.getObjectPosition(h, sim.handle_world)
        sim.setObjectPosition(h, sim.handle_world, [p[0] + mv.get("dx", 0.0), p[1] + mv.get("dy", 0.0), p[2]])
        print(f"{mv['path']} corrido ({mv.get('dx', 0.0)}, {mv.get('dy', 0.0)}) m")
    man = cfg.get("manipulation", {})
    for name in man.get("places", []):
        pl = BH.PLACES[name]
        for path in pl.get("quitar", []):
            h = sim.getObject(path, {"noError": True})
            if h == -1:
                continue
            if sim.getModelProperty(h) & sim.modelproperty_not_model == 0:
                sim.removeModel(h)
            else:
                sim.removeObjects([h])
            print(f"{name}: quitado {path}")
        sx, sy = pl["x"][1] - pl["x"][0], pl["y"][1] - pl["y"][0]
        cx, cy = sum(pl["x"]) / 2, sum(pl["y"]) / 2
        _static_box(sim, f"superficie_{name}", [sx, sy, pl["top"]], [cx, cy, pl["top"] / 2],
                    respondable=pl["col"], visible=False)
        if pl.get("elevar"):
            e = pl["elevar"]
            hm = sim.getObject(pl["mueble"])
            pm = sim.getObjectPosition(hm, sim.handle_world)
            sim.setObjectPosition(hm, sim.handle_world, [pm[0], pm[1], pm[2] + e])
            k = 0
            for x in pl["x"]:
                for y in pl["y"]:
                    _static_box(sim, f"cubo_pata_{k}", [0.12, 0.12, e],
                                [x + (0.06 if x == pl["x"][0] else -0.06), y + (0.06 if y == pl["y"][0] else -0.06), e / 2],
                                rgb=[0.35, 0.25, 0.18])
                    k += 1
            print(f"{name}: {pl['mueble']} elevado {e * 100:.0f} cm sobre 4 cubos (superficie a {pl['top']} m)")
        if pl.get("cojin"):
            _static_box(sim, f"cojin_{name}", [sx, sy, pl["cojin"]], [cx, cy, pl["top"] - pl["cojin"] / 2],
                        rgb=[0.55, 0.47, 0.40])
            print(f"{name}: cojín de {pl['cojin'] * 100:.0f} cm (asiento a {pl['top']} m)")
    if man.get("arms"):
        post = yaml.safe_load(open(os.path.join(PROJ, "sam_manipulacion", "config", "arm_postures.yaml")))[man["arms"]]
        J = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
        for q in post.values():
            for n, v in q.items():
                sim.setJointPosition(J[n], float(v))
                sim.setJointTargetPosition(J[n], float(v))
        print(f"SAM: brazos en {man['arms']}")
    if man.get("cameras"):
        mp = os.path.join(PROJ, "sam_manipulacion")
        AC.add(sim, os.path.join(mp, "config", "cameras.yaml"), os.path.join(mp, "urdf", "sam.urdf"),
               os.path.join(mp, "config", "sam_export.json"))
    if with_objects:
        for o in man.get("objects", []):
            pl, oc = BH.PLACES[o["place"]], BH.OBJECTS[o["kind"]]
            T = BH.place_frame(pl, 0.0)
            p = T @ np.array([pl["E"] + o["bf"][0], o["bf"][1], 0.0, 1.0])
            h = BH.make_object(sim, o["alias"], oc)
            sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], pl["top"] + oc["size"][2] / 2 + 0.002])
            sim.setObjectOrientation(h, sim.handle_world,
                                     [0, 0, math.atan2(T[1, 0], T[0, 0]) + math.radians(o.get("yaw", 0.0))])
            print(f"objeto {o['alias']} ({o['kind']}) en {o['place']}: ({p[0]:.3f}, {p[1]:.3f})")
    for b in cfg.get("bins", []):
        h = BH.make_object(sim, b["name"], {"partes": BH.bin_parts(), "mass": 1.0, "rgb": BH.BIN["rgb"]})
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        sim.setObjectPosition(h, sim.handle_world, [b["xy"][0], b["xy"][1], BH.BIN["alto"] / 2 + 0.001])
        sim.setObjectOrientation(h, sim.handle_world, [0, 0, 0])
        sim.resetDynamicObject(h)
        print(f"{b['name']} en ({b['xy'][0]}, {b['xy'][1]})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--house", default=os.path.join(PROJ, "scene_house.zip"))
    ap.add_argument("--sam", default=os.path.join(PROJ, "SAM.ttm"))
    ap.add_argument("--lca", default=os.path.join(PROJ, "LCA refroma5.ttt"))
    ap.add_argument("--config", default=os.path.join(PKG, "config", "house.yaml"))
    ap.add_argument("--out", default=os.path.join(PKG, "scenes", "scene_house_sam.ttt"))
    ap.add_argument("--no-people", action="store_true")
    ap.add_argument("--dock", default=os.path.join(PKG, "config", "dock.yaml"))
    ap.add_argument("--only-cleaning", action="store_true",
                    help="sólo pone/actualiza la base de carga y dirt_view.lua en la escena ya generada (--out)")
    ap.add_argument("--only-camera", action="store_true",
                    help="sólo aplica los parches de los scripts de la cabeza (cámara/cuello y cara) en la escena ya generada (--out)")
    ap.add_argument("--only-people", action="store_true",
                    help="sólo rehace las personas (people_static y people_walking) en la escena ya generada (--out)")
    ap.add_argument("--only-script", action="store_true",
                    help="sólo reemplaza coppelia/sam_ros2.lua en la escena ya generada (--out)")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config, encoding="utf-8"))

    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(0.2)
    if a.only_script:
        sim.loadScene(os.path.abspath(a.out))
        h = sim.getObject("/Sam/sam_ros2")
        code = open(os.path.join(PKG, "coppelia", "sam_ros2.lua"), encoding="utf-8").read()
        sim.setObjectStringParam(h, sim.scriptstringparam_text, code)
        sim.saveScene(os.path.abspath(a.out))
        print("sam_ros2.lua actualizado en", os.path.abspath(a.out))
        return
    if a.only_people:
        sim.loadScene(os.path.abspath(a.out))
        # todas las personas de la escena fuera (también las que ya no están en la configuración) y de nuevo
        for h in sim.getObjectsInTree(sim.handle_scene, sim.handle_all, 2):
            if sim.getObjectAlias(h, 0).startswith(("persona_quieta_", "persona_camina_")):
                sim.removeModel(h)
        for p in cfg.get("people_static", []):
            add_static(sim, p)
        for p in cfg.get("people_walking", []):
            add_walking(sim, p)
        sim.saveScene(os.path.abspath(a.out))
        print(f"personas rehechas ({len(cfg.get('people_static', []))} quietas, {len(cfg.get('people_walking', []))} "
              "caminando); escena guardada:", os.path.abspath(a.out))
        return
    if a.only_camera:
        sim.loadScene(os.path.abspath(a.out))
        patch_camera(sim, sim.getObject("/Sam"))
        patch_face(sim, sim.getObject("/Sam"))
        sim.saveScene(os.path.abspath(a.out))
        print("escena guardada:", os.path.abspath(a.out))
        return
    if a.only_cleaning:
        sim.loadScene(os.path.abspath(a.out))
        add_cleaning(sim, a.dock)
        sim.saveScene(os.path.abspath(a.out))
        print("escena guardada:", os.path.abspath(a.out))
        return
    if not os.path.exists(a.sam):
        extract_sam(sim, os.path.abspath(a.lca), os.path.abspath(a.sam))

    tmp = tempfile.mkdtemp(prefix="house_")
    with zipfile.ZipFile(a.house) as z:
        z.extract("scene_house.ttt", tmp)
    sim.loadScene(os.path.join(tmp, "scene_house.ttt"))
    fix_house(sim)
    setup_sam(sim, os.path.abspath(a.sam), cfg["robot"]["start"])
    if not a.no_people:
        for p in cfg.get("people_static", []):
            add_static(sim, p)
        for p in cfg.get("people_walking", []):
            add_walking(sim, p)
        print(f"personas: {len(cfg.get('people_static', []))} quietas, {len(cfg.get('people_walking', []))} caminando")
    # manipulación (muebles, basureros, cámaras, física): también en la casa vacía, para que el mapa tenga los
    # basureros y la cama/sofá como quedan; sin objetos (están sobre los muebles, por encima del láser)
    add_manipulation(sim, cfg, sim.getObject("/Sam"), with_objects=not a.no_people)
    if not a.no_people:      # la casa vacía (para mapear) va sin base: el mapa es de la casa tal cual
        add_cleaning(sim, a.dock)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    sim.saveScene(os.path.abspath(a.out))
    print("escena guardada:", os.path.abspath(a.out))


if __name__ == "__main__":
    main()
