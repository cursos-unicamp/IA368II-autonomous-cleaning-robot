#!/usr/bin/env python3
"""Escenas de manipulación en la casa: la escena final de Kevin (sam_coppelia/scenes/scene_house_sam.ttt, que NO
se modifica) con SAM frente a un lugar de recogida (PLACES) y objetos tipo basura encima. Necesita un CoppeliaSim
4.10 abierto con interfaz y el ZMQ en --port, y el URDF ya generado (make_urdf.py).

    python3 sam_manipulacion/tools/build_house_manip.py --lugar mesa_cocina   # → scenes/house_mesa_cocina.ttt
    (lugares: mesa_cocina, mesa_sala, sofa, cama)

Cambios sobre la copia (medidos el 2026-11-24, ver README):
  1. SAM frente al borde del lugar, con la base metida bajo el tablero hasta donde lo permite el torso (`E`), base
     fija y brazos en arms_down. Se quitan los muebles que estorban (`quitar`).
  2. Caja «superficie» invisible con la huella y la altura del lugar (pick_check y MoveIt la usan); con colisión si
     el mueble no es respondable (`col`).
  3. Motor: Bullet, el de Kevin (con MuJoCo la navegación tiene conflictos), con 400 iteraciones del solver en vez
     de 100 (--bullet-iter): con 100 la cadena del brazo cede 6–14 mm bajo la mano. Con --motor mujoco:
     - SAM sin choques internos: la envolvente convexa de la palma toca las falanges y se vuelve inestable;
     - paredes sin colisión: son una sola malla cóncava y MuJoCo usa su envolvente convexa, que llena la casa.
  4. Sin el script de la animación de la cara (/Sam/Face: sin sus imágenes llamaba a la consola en cada paso) ni el
     de la cámara de la cara (/Sam/script): movía HeadYaw/HeadPitch hacia sus propios objetivos en
     cada paso y anulaba al controlador de la cabeza. Queda sam_ros2.lua de Kevin (odometría, láser, TF).
  5. Cámaras de config/cameras.yaml (add_cameras.py) y los objetos de OBJECTS.
La barra de la cocina (0,98 m) se retiró como lugar: queda 7 cm sobre el hombro de SAM (README).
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
PROJ = os.path.dirname(PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

KEVIN_SCENE = os.path.join(PROJ, "sam_coppelia", "scenes", "scene_house_sam.ttt")
BASE_FRONT = 0.278              # frente de la base de SAM respecto de base_footprint (mallas de la base)

# Lugares donde SAM recoge objetos (medidos en la escena de Kevin el 2026-11-24). Superficie: caja en el mundo
# (x, y, z de arriba); `col`: el mueble no es respondable y se agrega una caja de colisión invisible con su huella;
# `borde`: el lado por el que se acerca SAM ("-y" = se para al sur mirando a +y); `x`: posición a lo largo del borde;
# `E`: distancia de base_footprint al borde. La base de SAM mide 0,23 m de alto y el torso, por encima de 0,64 m,
# sobresale 0,20 m: bajo una mesa (tablero 0,64–0,70) la base entra unos 4 cm y el borde queda a 0,25 m.
# `grosor`: mesa con patas en las esquinas: en MoveIt sólo el tablero (0,62–0,71 m), no un bloque hasta el piso.
# `quitar`: muebles de la copia que estorban (la silla del medio del lado sur de la mesa del comedor).
# `modo`: agarre de costado (palma vertical) o con los dedos abajo; `posturas`: (HipPitch, KneePitch) a probar en
# orden, la primera es la de reposo; `zona`: dónde se ponen los objetos en la prueba (base_footprint, respecto del
# borde; izquierda y > 0); `objetos`: los que se ponen (y dónde, respecto del borde); `aparte`: adónde van los demás
# durante pick_check.
# Lugares bajos (0,38–0,40 m, medidos con las mallas el 2026-11-25): la mano de costado no llega; con los dedos abajo
# el TCP queda a ≥ 8,8 cm de la superficie, así que sólo objetos altos (taza, botella delgada, cintura). Los muebles
# no son respondables: `col` agrega la caja de colisión (hasta el piso), y la base de SAM (frente a 0,278 m) queda a
# 2 cm del borde. Postura del estudio de alcance: cadera −0,4 y rodilla −0,35 (torso a 43°) alcanzan 9/9 puntos con
# el TCP entre 8 y 14 cm sobre la superficie; erguido o sólo con la cadera, no.
# La taza (9 cm) no entra: con los dedos abajo el TCP queda a ≥ 8,8 cm, sobre su borde (agarre.down_grasp); la
# lata (12,2 cm) sí, con la preforma «preforma_abajo» y 29 mm de holgura.
ALTOS = {"lata": (0.08, -0.14), "botella_delgada": (0.07, 0.14), "cintura": (0.08, 0.0)}
# objetos del agarre aprendido (2026-11-26, pedido de Ervin): sólo banana y botella en los lugares bajos
BAJOS = {"banana": (0.08, -0.14), "botella_delgada": (0.08, 0.14)}
LOW = {"top": 0.0, "col": True, "E": 0.30, "modo": "abajo", "aparte": "piso", "objetos": BAJOS,
       "posturas": [(-0.4, -0.35), (-0.55, -0.2), (-0.7, -0.2), (-0.55, -0.35)],
       "zona": {"x": (0.04, 0.12), "y": (0.08, 0.22)}}
PLACES = {
    "mesa_cocina": {"mueble": "/house/dinertable", "x": (0.71, 2.11), "y": (0.68, 1.48), "top": 0.70, "col": False,
                    "borde": "-y", "pos": 1.33, "E": 0.25, "quitar": ["/house/diningchair[1]"], "grosor": 0.08},
    # mesa de centro de la sala: tablero (óvalo blanco) a 0,372 m según la cámara de la cabeza (el marco, a 0,38);
    # SAM del lado norte (el sofá queda al sur)
    "mesa_sala": {**LOW, "mueble": "/house/smalltable", "x": (0.38, 1.98), "y": (-1.95, -1.15), "top": 0.372,
                  "borde": "+y", "pos": 1.18},
    # sofá oeste: sólo el asiento (0,40 m entre los apoyabrazos de 0,70 m, x 0,40–0,90, fondo hasta el respaldo)
    # cojín de 8 cm sobre el asiento (2026-11-26, pedido de Ervin: a 0,40 m la mano con los dedos abajo trabajaba en su
    # límite): el asiento queda a 0,48 m. Sólo en la copia de prueba; el sofá de Kevin no se toca.
    "sofa": {**LOW, "mueble": "/house/sofa[0]", "x": (0.40, 0.90), "y": (-3.17, -2.67), "top": 0.48, "cojin": 0.08,
             "borde": "+y", "pos": 0.65, "zona": {"x": (0.04, 0.12), "y": (0.04, 0.12)},   # banana: lejos de los apoyabrazos
             "objetos": {"banana": (0.08, -0.12), "botella_delgada": (0.08, 0.12)}},
    # cama: colchón a 0,38–0,40 m (las almohadas, a 0,55, quedan al norte de y 4,9); SAM del lado oeste
    # el borde del colchón es redondeado: a < 6 cm del borde el objeto queda en parte tapado (error de 12–16 mm)
    # cama elevada 11 cm sobre cuatro cubos en las patas (2026-11-26, pedido de Ervin: a 0,39 m quedaba muy baja para
    # agarrar; primero 8 cm, luego 3 más): el colchón queda a 0,50 m. Sólo en la copia de prueba; la cama de Kevin no se toca.
    # SAM 5 cm más cerca del borde (E 0,25 en vez de 0,30; pedido de Ervin: quedaba lejos de la cama)
    "cama": {**LOW, "mueble": "/house/Bed", "x": (10.16, 11.59), "y": (3.41, 4.90), "top": 0.50, "elevar": 0.11, "E": 0.25,
             "borde": "-x", "pos": 4.10, "zona": {"x": (0.07, 0.13), "y": (0.08, 0.22)},
             # botella en la cama RETIRADA (2026-11-26, decisión de Ervin): 5 demostraciones sostenidas (mano derecha)
             # y su GMM (config/grasp_demo_gmm_cama.json), pero el automático sostiene ~1 de 3 y al fallar los dedos
             # inclinan la botella y la tiran por el borde (results/sam/pick/demos/cama). Para reactivarla, descomentar.
             "objetos": {"banana": BAJOS["banana"],
                         # "botella_delgada": BAJOS["botella_delgada"],
                         }},
}
# barra (countertop, 0,98 m): retirada como lugar de recogida (7 cm sobre el hombro; ver README)
COUNTER = {"x": (0.0, 2.80), "y": (3.06, 3.66), "top": 0.98}

# Objetos (tipo basura). size = caja envolvente (x, y, z); "partes": primitivas agrupadas (compuesto), con su
# centro relativo al centro de la caja envolvente; `agarre_local`: punto de agarre (centro del cuerpo) en el marco
# del objeto. `bf`: posición inicial respecto del borde (adelante, izquierda).
BAN_D = 0.035 * 1.5    # diámetro de la banana (m): 3,5 cm × 1,5 = 5,25 cm (2026-11-25, pedido de Ervin; antes × 1,25)
OBJECTS = {
    "caja": {"shape": "cuboid", "size": [0.05, 0.05, 0.05], "mass": 0.05, "bf": (0.06, 0.20), "rgb": [0.85, 0.2, 0.2]},
    "bola_papel": {"shape": "sphere", "size": [0.06, 0.06, 0.06], "mass": 0.02, "bf": (0.06, 0.08),
                   "rgb": [0.92, 0.92, 0.9]},
    "platano": {"shape": "cuboid", "size": [0.035, 0.17, 0.03], "mass": 0.12, "bf": (0.07, -0.06),
                "rgb": [0.95, 0.85, 0.2]},
    "taza": {"size": [0.11, 0.08, 0.09], "mass": 0.15, "bf": (0.08, -0.20), "rgb": [0.3, 0.7, 0.4],
             "agarre_local": [-0.015, 0, 0],                                         # centro del cuerpo, sin el asa
             "partes": [("cylinder", [0.08, 0.08, 0.09], [-0.015, 0, 0]),          # cuerpo
                        ("cuboid", [0.03, 0.012, 0.06], [0.04, 0, 0])]},            # asa
    # masas reducidas el 2026-11-25 (pedido de Ervin: «basura», casos demostrativos): botella 80 → 40 g, banana 120 → 60 g
    # botella con dos anillos de Ø 5,8 cm × 1,5 cm (2026-11-25, propuesta de Ervin): el superior, justo encima de la zona
    # de agarre (12–13,5 cm), descansa sobre los dedos al levantar y frena el resbalón (como la «cintura», que era lo
    # único que se sostenía); el inferior (1,5–3 cm) marca la zona y estabiliza. Cuerpo Ø 5 cm × 18 cm.
    "botella_delgada": {"size": [0.058, 0.058, 0.18], "mass": 0.04, "bf": (0.07, 0.32), "rgb": [0.25, 0.5, 0.9],
                        "ancho_agarre": 0.05, "variante": "anillos", "simetrico": True,   # el rumbo no importa
                        "partes": [("cylinder", [0.05, 0.05, 0.18], [0, 0, 0]),
                                   ("cylinder", [0.058, 0.058, 0.015], [0, 0, 0.1275 - 0.09]),
                                   ("cylinder", [0.058, 0.058, 0.015], [0, 0, 0.0225 - 0.09])]},
    # banana: arco horizontal de 5 cilindros (Ø BAN_D: 3,5 cm × 1,5 desde el 2026-11-25, pedido de Ervin para
    # la teleoperación; 18 cm de largo, 120 g), eje largo = y local, combada hacia +x; `agarre_local`: centro del
    # segmento del medio (el arco deja el centro de la caja envolvente afuera)
    "banana": {"size": [0.06 + BAN_D - 0.035, 0.175 + (BAN_D - 0.035) / 2, BAN_D], "mass": 0.06, "bf": (0.30, 0.0),
               "rgb": [0.95, 0.82, 0.15], "agarre_local": [-0.0078, 0, 0],
               "partes": [("cylinder", [BAN_D, BAN_D, 0.040], xy, [-math.pi / 2, 0, th]) for xy, th in (
                   ([+0.0078, -0.0691, 0], +0.4468), ([-0.0038, -0.0354, 0], +0.2234), ([-0.0078, 0.0, 0], 0.0),
                   ([-0.0038, +0.0354, 0], -0.2234), ([+0.0078, +0.0691, 0], -0.4468))]},
    "lata": {"shape": "cylinder", "size": [0.066, 0.066, 0.122], "mass": 0.03, "bf": (0.08, -0.42),
             "rgb": [0.75, 0.1, 0.15]},                                              # lata de gaseosa vacía
    "cintura": {"size": [0.065, 0.065, 0.16], "mass": 0.08, "bf": (0.07, -0.32), "rgb": [0.8, 0.45, 0.15],
                "partes": [("cylinder", [0.065, 0.065, 0.05], [0, 0, -0.055]),      # base
                           ("cylinder", [0.035, 0.035, 0.07], [0, 0, 0]),           # cintura
                           ("cylinder", [0.065, 0.065, 0.04], [0, 0, 0.06])]},      # cabeza
}


def place_frame(pl, z_bf):
    """base_footprint en el mundo para el lugar: frente al borde, a E de él."""
    yaw = {"-y": math.pi / 2, "+y": -math.pi / 2, "-x": 0.0, "+x": math.pi}[pl["borde"]]
    if pl["borde"] in ("-y", "+y"):
        edge = pl["y"][0] if pl["borde"] == "-y" else pl["y"][1]
        y = edge - pl["E"] if pl["borde"] == "-y" else edge + pl["E"]
        return kin.tf(kin.axis_angle([0, 0, 1], yaw), [pl["pos"], y, z_bf])
    edge = pl["x"][0] if pl["borde"] == "-x" else pl["x"][1]
    x = edge - pl["E"] if pl["borde"] == "-x" else edge + pl["E"]
    return kin.tf(kin.axis_angle([0, 0, 1], yaw), [x, pl["pos"], z_bf])


# basureros: cajas abiertas (piso + 4 paredes de 1 cm), estáticas, en el piso LEJOS detrás de SAM, a 150° del frente y a
# 0,75 m del pivote de giro (2026-11-26: más cerca estorbaban al brazo y al cuerpo al flexionar rodillas y cadera). Para
# soltar, la base se mueve entera: gira 126.4° en el lugar (sobre el punto medio del eje de las ruedas, como una base
# diferencial), avanza 0.33 m hacia el basurero, suelta con la mano sobre su centro (0,72 m, torso a −0,3), retrocede
# y vuelve a girar a la pose exacta de antes. Abertura a 0,55 m.
BIN = {"lado": 0.24, "alto": 0.55, "pared": 0.01, "rgb": [0.25, 0.55, 0.25]}
GIRO = {"pivote": (0.063, 0.0), "angulo": math.radians(126.42), "avance": 0.330, "suelta": (0.42, 0.30, 0.72),
        "torso": -0.3}
BINS = {"basurero_der": (-0.587, -0.375), "basurero_izq": (-0.587, 0.375)}      # (x, y) en base_footprint
# retroceso antes de girar (2026-11-26, pedido de Ervin: girando pegado a la mesa un brazo golpeaba su borde): la base
# retrocede RETROCESO en línea recta, gira y avanza lo justo para que el basurero quede donde quedaba con GIRO
RETROCESO = 0.25


def giro_con_retroceso(lado, d=RETROCESO):
    """(ángulo con signo, avance) tras retroceder d, de modo que el basurero de ese lado quede en el mismo punto
    relativo a la base que con GIRO (sin retroceso). lado "R" (basurero_der, giro horario) o "L"."""
    sg = -1 if lado == "R" else 1
    B = np.array(BINS["basurero_der" if lado == "R" else "basurero_izq"])
    P = np.array(GIRO["pivote"])

    def Rm(t):
        return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    th = sg * GIRO["angulo"]
    O2 = P + Rm(th) @ (-P) + GIRO["avance"] * np.array([math.cos(th), math.sin(th)])
    b = Rm(th).T @ (B - O2)                       # el basurero visto desde la base, sin retroceso
    D = B - (P - [d, 0])
    av = math.sqrt(D @ D - b[1] ** 2) + P[0] - b[0]
    v = np.array([av - P[0] + b[0], b[1]])
    ang = math.atan2(D[1], D[0]) - math.atan2(v[1], v[0])
    return (ang + math.pi) % (2 * math.pi) - math.pi, av


def bin_parts():
    L, H, t = BIN["lado"], BIN["alto"], BIN["pared"]
    return [("cuboid", [L, L, t], [0, 0, -H / 2 + t / 2]),
            ("cuboid", [L, t, H], [0, L / 2 - t / 2, 0]), ("cuboid", [L, t, H], [0, -L / 2 + t / 2, 0]),
            ("cuboid", [t, L, H], [L / 2 - t / 2, 0, 0]), ("cuboid", [t, L, H], [-L / 2 + t / 2, 0, 0])]


def make_object(sim, name, o):
    kinds = {"cuboid": sim.primitiveshape_cuboid, "sphere": sim.primitiveshape_spheroid,
             "cylinder": sim.primitiveshape_cylinder}
    if "partes" not in o:
        h = sim.createPrimitiveShape(kinds[o["shape"]], o["size"])
    else:
        hs = []
        for part in o["partes"]:
            kind, size, c = part[:3]
            hp = sim.createPrimitiveShape(kinds[kind], size)
            sim.setObjectPosition(hp, sim.handle_world, list(c))
            if len(part) > 3:                       # orientación de la parte (euler de CoppeliaSim)
                sim.setObjectOrientation(hp, sim.handle_world, list(part[3]))
            hs.append(hp)
        h = sim.groupShapes(hs)
        # marco del compuesto en el centro de la caja envolvente, alineado al mundo (las partes están centradas en 0)
        sim.relocateShapeFrame(h, [0, 0, 0, 0, 0, 0, 1])
    sim.setObjectAlias(h, name)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 0)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
    sim.setShapeMass(h, o["mass"])
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, o["rgb"])
    return h


def mat(sim, h):
    return np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--scene", default=KEVIN_SCENE)
    ap.add_argument("--lugar", default="mesa_cocina", choices=list(PLACES))
    ap.add_argument("--out", default=None, help="por defecto scenes/house_<lugar>.ttt")
    ap.add_argument("--motor", choices=["mujoco", "bullet"], default="bullet",
                    help="bullet (el de Kevin, no afecta la navegación) o mujoco (ver README)")
    ap.add_argument("--bullet-iter", type=int, default=400,
                    help="iteraciones del solver de Bullet (Kevin: 100). Con 100 la cadena del brazo cede 6–14 mm bajo "
                         "la mano; con 400, 1–2,5 mm (0,63× tiempo real frente a 0,70×)")
    ap.add_argument("--bullet-step", type=float, default=0.0, help="paso interno de Bullet en s (0 = el de Kevin, 5 ms)")
    ap.add_argument("--sin-personas", action="store_true", help="quitar las 7 personas (más rápido)")
    ap.add_argument("--liviana", action="store_true",
                    help="banco de pruebas: sólo SAM, el mueble del lugar, el piso, las luces y los objetos (sin la casa "
                         "ni las personas) → scenes/banco_<lugar>.ttt. Para iterar rápido; validar después en la casa")
    a = ap.parse_args()
    pl = PLACES[a.lugar]
    out = a.out or os.path.join(PKG, "scenes", f"{'banco' if a.liviana else 'house'}_{a.lugar}.ttt")
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            pass
    sim.loadScene(os.path.abspath(a.scene))
    print("escena de Kevin cargada:", a.scene)
    sam = sim.getObject("/Sam")

    # script de la cámara de la cara (controla la cabeza)
    for h in sim.getObjectsInTree(sam, sim.sceneobject_script):
        if sim.getObjectAlias(h, 1) == "/Sam/script":
            sim.removeObjects([h])
            print("quitado /Sam/script (cámara de la cara: movía la cabeza)")
    # script de la animación de la cara (/Sam/Face): busca las imágenes en «_face animation/» junto a la escena, que
    # no está en el repositorio; en cada paso hace io.popen('dir …') y print, sin animar nada (el registro crecía
    # 3 MB por prueba y en la escena liviana la simulación no arrancaba). Es decorativo: se quita.
    sf = sim.getScript(sim.scripttype_simulation, sim.getObject("/Sam/Face"))
    if sf != -1:
        sim.removeScript(sf)
        print("quitado el script de /Sam/Face (animación de la cara, sin imágenes)")
    for path in pl.get("quitar", []):
        h = sim.getObject(path)
        sim.removeModel(h) if sim.getModelProperty(h) & sim.modelproperty_not_model == 0 else sim.removeObjects([h])
        print("quitado", path)

    # SAM frente al borde del lugar
    T_sam_bf = np.array(ex["T_sam_base_footprint"])
    z_bf = (mat(sim, sam) @ T_sam_bf)[2, 3]
    T_w_bf = place_frame(pl, z_bf)
    sim.setObjectMatrix(sam, sim.handle_world, (T_w_bf @ kin.inv(T_sam_bf))[:3, :].reshape(-1).tolist())
    sim.setObjectInt32Param(sam, sim.shapeintparam_static, 1)
    sim.resetDynamicObject(sam)
    J = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
    for q in rest.values():
        for n, v in q.items():
            sim.setJointPosition(J[n], float(v))
            sim.setJointTargetPosition(J[n], float(v))
    print(f"SAM: base_footprint en ({T_w_bf[0, 3]:.3f}, {T_w_bf[1, 3]:.3f}), borde a {pl['E']} m, base fija")

    # superficie: caja de colisión invisible si el mueble no es respondable; siempre una caja «superficie» (para
    # pick_check y MoveIt: la huella y la altura del lugar)
    sx, sy = pl["x"][1] - pl["x"][0], pl["y"][1] - pl["y"][0]
    col = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [sx, sy, pl["top"]])
    sim.setObjectAlias(col, "superficie")
    sim.setObjectPosition(col, sim.handle_world, [sum(pl["x"]) / 2, sum(pl["y"]) / 2, pl["top"] / 2])
    sim.setObjectInt32Param(col, sim.shapeintparam_respondable, 1 if pl["col"] else 0)
    sim.setObjectInt32Param(col, sim.objintparam_visibility_layer, 0)      # invisible para cámaras y vista
    print(f"superficie {a.lugar}: {sx:.2f} × {sy:.2f} m a {pl['top']} m" + (" (con colisión)" if pl["col"] else ""))
    if pl.get("elevar"):         # mueble levantado sobre cuatro cubos en las esquinas (bajo las patas)
        hm = sim.getObject(pl["mueble"])
        pm = sim.getObjectPosition(hm, sim.handle_world)
        sim.setObjectPosition(hm, sim.handle_world, [pm[0], pm[1], pm[2] + pl["elevar"]])
        e_ = pl["elevar"]
        for k_, (cx, cy) in enumerate([(pl["x"][i], pl["y"][j]) for i in (0, 1) for j in (0, 1)]):
            cx += 0.06 if cx == pl["x"][0] else -0.06
            cy += 0.06 if cy == pl["y"][0] else -0.06
            cb = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.12, 0.12, e_])
            sim.setObjectAlias(cb, f"cubo_pata_{k_}")
            sim.setObjectPosition(cb, sim.handle_world, [cx, cy, e_ / 2])
            sim.setObjectInt32Param(cb, sim.shapeintparam_static, 1)
            sim.setObjectInt32Param(cb, sim.shapeintparam_respondable, 1)
            sim.setShapeColor(cb, None, sim.colorcomponent_ambient_diffuse, [0.35, 0.25, 0.18])
        print(f"{pl['mueble']} elevado {e_ * 100:.0f} cm sobre 4 cubos: superficie a {pl['top']} m")
    if pl.get("cojin"):          # cojín visible sobre el asiento (la superficie de colisión ya llega a su cara de arriba)
        cj = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [sx, sy, pl["cojin"]])
        sim.setObjectAlias(cj, "cojin")
        sim.setObjectPosition(cj, sim.handle_world, [sum(pl["x"]) / 2, sum(pl["y"]) / 2, pl["top"] - pl["cojin"] / 2])
        sim.setObjectInt32Param(cj, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(cj, sim.shapeintparam_respondable, 1)
        sim.setShapeColor(cj, None, sim.colorcomponent_ambient_diffuse, [0.55, 0.47, 0.40])
        print(f"cojín de {pl['cojin'] * 100:.0f} cm: asiento a {pl['top']} m")

    # motor
    sim.setInt32Param(sim.intparam_dynamic_engine, sim.physics_mujoco if a.motor == "mujoco" else sim.physics_bullet)
    if a.motor == "mujoco":
        n = 0
        for h in sim.getObjectsInTree(sam, sim.sceneobject_shape):
            if sim.getObjectInt32Param(h, sim.shapeintparam_respondable):
                m = sim.getObjectInt32Param(h, sim.shapeintparam_respondable_mask)
                sim.setObjectInt32Param(h, sim.shapeintparam_respondable_mask, m & 0xff00)
                n += 1
        walls = sim.getObject("/house/walls")
        sim.setObjectInt32Param(walls, sim.shapeintparam_respondable, 0)
        sim.resetDynamicObject(walls)
        print(f"motor MuJoCo: {n} formas de SAM sin choque interno; paredes sin colisión")
    else:
        if a.bullet_iter:
            sim.setEngineInt32Param(sim.bullet_global_constraintsolvingiterations, -1, a.bullet_iter)
        if a.bullet_step:
            sim.setEngineFloatParam(sim.bullet_global_stepsize, -1, a.bullet_step)
        print(f"motor Bullet (el de Kevin): {sim.getEngineInt32Param(sim.bullet_global_constraintsolvingiterations, -1)} "
              f"iteraciones, paso {1000 * sim.getEngineFloatParam(sim.bullet_global_stepsize, -1):.1f} ms")

    if a.liviana:
        # el mueble sale de /house (queda en su lugar) y se borra el resto de la casa y las personas
        h = sim.getObject(pl["mueble"])
        sim.setObjectParent(h, -1, True)
        sim.removeModel(sim.getObject("/house"))
        # sus scripts buscan /house (abrir puertas, listar muebles): sin la casa fallan y la simulación se pausa
        for path in ("/scene_setup", "/objects_Locator", "/objects"):
            if sim.getObject(path, {"noError": True}) != -1:
                sim.removeObjects([sim.getObject(path)])
        a.sin_personas = True
        print(f"banco de pruebas: sólo {pl['mueble']} de la casa")
    if a.sin_personas:
        for h in sim.getObjectsInTree(sim.handle_scene, sim.handle_all, 2):
            if sim.getObjectAlias(h, 0).startswith("persona_"):
                sim.removeModel(h)
        print("sin personas")

    # objetos y cámaras
    for name, o in OBJECTS.items():
        if "objetos" in pl and name not in pl["objetos"]:
            continue
        bf = pl.get("objetos", {}).get(name, o["bf"])
        h = make_object(sim, name, o)
        p = T_w_bf @ np.array([pl["E"] + bf[0], bf[1], 0.0, 1.0])
        sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], pl["top"] + o["size"][2] / 2 + 0.002])
        sim.setObjectOrientation(h, sim.handle_world, [0, 0, math.atan2(T_w_bf[1, 0], T_w_bf[0, 0])])
        print(f"objeto {name} en base_footprint ({pl['E'] + bf[0]:.3f}, {bf[1]:.3f})")
    for name, (bx, by) in BINS.items():
        h = make_object(sim, name, {"partes": bin_parts(), "mass": 1.0, "rgb": BIN["rgb"]})
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        p = T_w_bf @ np.array([bx, by, 0.0, 1.0])
        sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], BIN["alto"] / 2 + 0.001])
        sim.setObjectOrientation(h, sim.handle_world, [0, 0, math.atan2(T_w_bf[1, 0], T_w_bf[0, 0])])
        print(f"{name} en base_footprint ({bx:.2f}, {by:.2f}), abertura a {BIN['alto']:.2f} m")
    import add_cameras
    add_cameras.add(sim, os.path.join(PKG, "config", "cameras.yaml"), os.path.join(PKG, "urdf", "sam.urdf"),
                    os.path.join(PKG, "config", "sam_export.json"))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    sim.saveScene(os.path.abspath(out))
    print("escena guardada:", os.path.abspath(out))


if __name__ == "__main__":
    main()
