#!/usr/bin/env python3
"""Teleoperación de UNA MANO de SAM (--lado R derecha, L izquierda) con el teclado, para grabar demostraciones de agarre.

Requiere CoppeliaSim CON interfaz (puerto 23000) con una escena de banco o de la casa, y el puente, move_group y el
detector corriendo en el dominio ROS por defecto (los de las pruebas: bridge.launch.py casa:=true, …).

    python3 sam_manipulacion/tools/teleop_demo.py --objeto banana --lugar mesa_cocina

Teclas (una pulsación = un paso; mayúscula = paso grande):
  w / s   mano adelante / atrás          a / d   izquierda / derecha        r / f   arriba / abajo
  q / e   girar alrededor de la vertical (rumbo)
  i / k   inclinar los dedos hacia abajo / arriba (cabeceo de la mano)
  u / o   rotar la palma alrededor de los dedos (alabeo)
  z / x   torso más / menos inclinado (HipPitch)          , / .   rodillas más / menos flexionadas (KneePitch)
  1 2 3   preforma: pinza / fuerza / abierta          p   postura de cierre: pinza ↔ fuerza
  c / v   cerrar / abrir los dedos un paso (0 = preforma, 1 = cerrada)
  l       LEVANTAR 6 cm, esperar 2 s y medir si sostiene → se graba la demostración
  g       grabar la demostración sin levantar (como fallida)
  t       llevar el objeto agarrado al basurero de ese lado y soltarlo
  *       guardar la postura actual (cadera, rodillas y brazos) como pose base de este lugar
  +       guardar la postura del brazo como PUNTO DE PASO de la ruta reposo → pose base (sin chocar la mesa)
  9       brazo activo colgando (reposo), para enseñar la ruta desde ahí
  _       borrar la ruta de puntos de paso (vuelve la ruta fija: costado → arriba → frente)
  b       soltar, abrir y volver a la pose base (otro intento con la misma banana)
  n       nueva posición y orientación del objeto (al azar en la zona de la mano activa) y pose base
  0       volver a la pose base: brazo derecho extendido hacia adelante, mano abierta (también al iniciar)
  j       acercar automáticamente la mano 6 cm sobre el objeto (opcional)
  h       ayuda          ESC   salir

La orientación pedida se muestra junto con la lograda: el brazo tiene 5 juntas (sin pitch de muñeca) y no siempre
alcanza la orientación exacta; el error aparece en la línea de estado.

Cada demostración (una línea JSON en --out) guarda: pose del objeto en base_footprint (x, y, z, yaw), TCP y rotación de
la mano EN EL MARCO DEL OBJETO, juntas del brazo, inclinación del torso, preforma, postura, cierre, si sostuvo y cuánto
subió. tools/grasp_gmm.py las usa como datos de entrenamiento.
"""
import argparse
import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
import yaml
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.executors import MultiThreadedExecutor
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import agarre as A  # noqa: E402
from sam_manipulacion import kin  # noqa: E402
import build_house_manip as BH  # noqa: E402
import camera_check as CC  # noqa: E402
import pick_check as PC  # noqa: E402

SIDE = "R"          # lado de la mano (--lado); las poses de abajo están escritas para la DERECHA y se espejan


def unmirror(q, side):
    """juntas del lado `side` → con nombres y signos del brazo derecho (inversa de mirror)"""
    if side == "R":
        return dict(q)
    return {"R" + k[1:]: (-v if any(t in k for t in ("Roll", "Yaw")) else v) for k, v in q.items()}


def mirror(q, side):
    """juntas del brazo derecho → del lado pedido (izquierdo: prefijo L y signo opuesto en roll y yaw)"""
    if side == "R":
        return dict(q)
    return {"L" + k[1:]: (-v if any(t in k for t in ("Roll", "Yaw")) else v) for k, v in q.items()}
PRES = {"1": "preforma_pinza", "2": "preforma_fuerza", "3": "abierta"}
STEP = {"pos": 0.005, "ang": math.radians(5)}
LIFT = 0.06
# pose base: brazo derecho extendido hacia adelante, hombro horizontal y codo a medio doblar, palma vertical y
# dedos hacia adelante; con el torso en -0,15 el TCP queda ~(0,375, -0,14, 0,81) en base_footprint, ~10 cm sobre la
# mesa de la cocina y sobre la zona de la banana. Con el brazo casi estirado (TCP en x 0,42) no se podía bajar: sin
# alcance; desde aquí la IK baja 10 cm con error < 3 mm
BASE = {"RShoulderPitch": 0.05, "RShoulderRoll": -0.5, "RElbowYaw": 0.0, "RElbowRoll": 0.85, "RWristYaw": 0.0}
# objetos ALTOS (botella de 18 cm, tapa a 0,88 m): la pose base deja las yemas a 0,77 m y la mano caería sobre el objeto.
# Variante alta: TCP ~(0,33, -0,14, 0,98), yemas ≥ 0,93 m; desde ahí la IK baja la mano 20 cm (hasta media botella)
BASE_ALTO = {"RShoulderPitch": -0.45, "RShoulderRoll": -0.8, "RElbowYaw": 0.0, "RElbowRoll": 1.3, "RWristYaw": 0.0}


def rot(axis, ang):
    return kin.axis_angle(axis, ang)[:3, :3]


class Keys:
    """Lectura de una tecla sin Enter (terminal en modo cbreak)."""

    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *a):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def get(self, timeout=0.1):
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if r else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--objeto", default="banana", choices=list(BH.OBJECTS))
    ap.add_argument("--lado", default="R", choices=["R", "L"], help="mano derecha (R) o izquierda (L)")
    ap.add_argument("--lugar", default="mesa_cocina", choices=list(BH.PLACES))
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(PKG), "results", "sam", "pick", "demos",
                                                  "demos.jsonl"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--practica", action="store_true", help="no graba nada: sólo para acostumbrarse al control")
    ap.add_argument("--teclas", default=None, help="secuencia de teclas a ejecutar sin teclado (prueba o repetición)")
    ap.add_argument("--poses", default=None, help="JSON con poses fijas del objeto (lista «poses»: x, y, rumbo)")
    ap.add_argument("--auto", default=None, help="modelo de tools/demo_gmm.py: agarres AUTOMÁTICOS muestreados del GMM")
    ap.add_argument("--ensayos", type=int, default=10)
    ap.add_argument("--fotos", action="store_true", help="--auto: fotos de cada ensayo (llegada, cerrada, levantada)")
    ap.add_argument("--basurero", action="store_true", help="--auto: si sostiene, soltar el objeto en el basurero")
    ap.add_argument("--escala", type=float, default=1.0, help="escala de la covarianza al muestrear (< 1: más cerca de la media)")
    ap.add_argument("--bajar", type=float, default=None,
                    help="--auto: cuánto se baja la mano mientras cierra (m); por defecto 0,03 con la banana (como en las "
                         "demostraciones) y 0 con objetos altos (con la botella no se bajaba: el anillo la frena)")
    a = ap.parse_args()
    if a.bajar is None:
        a.bajar = 0.0 if BH.OBJECTS[a.objeto]["size"][2] > 0.08 else 0.03
    global SIDE
    SIDE = a.lado
    ARM, HAND = ("RightArm", "RightHand") if SIDE == "R" else ("LeftArm", "LeftHand")
    GROUP, OTHER = ("right_arm", "left_arm") if SIDE == "R" else ("left_arm", "right_arm")
    # copia de todo lo que se imprime en teleop.log (junto a --out), para revisarlo mientras se maneja
    os.makedirs(os.path.dirname(a.out), exist_ok=True)

    class Tee:
        def __init__(self, *fs):
            self.fs = fs

        def write(self, x):
            for f in self.fs:
                f.write(x)
                f.flush()

        def flush(self):
            for f in self.fs:
                f.flush()

    log = open(os.path.join(os.path.dirname(a.out), "teleop.log"), "a")
    sys.stdout = Tee(sys.__stdout__, log)
    sys.stderr = Tee(sys.__stderr__, log)
    PL = BH.PLACES[a.lugar]
    o_cfg = BH.OBJECTS[a.objeto]
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
    urdf = kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf"))
    IK = A.ArmIK(urdf, SIDE)
    G = A.Grasp(PKG, urdf)
    names = A.arm_joints(SIDE)
    sim = RemoteAPIClient(port=a.port).require("sim")
    sam = sim.getObject(ex["robot"])
    T_sbf = np.array(ex["T_sam_base_footprint"])
    obj = sim.getObject(f"/{a.objeto}")
    rng = np.random.default_rng(a.seed)

    def T_w_bf():
        return np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]]) @ T_sbf

    def T_obj():
        """pose del objeto en base_footprint (con `agarre_local` como origen)"""
        Tb = kin.inv(T_w_bf()) @ np.vstack([np.array(sim.getObjectMatrix(obj, sim.handle_world)).reshape(3, 4),
                                            [0, 0, 0, 1]])
        Tb[:3, 3] = Tb[:3, 3] + Tb[:3, :3] @ np.array(o_cfg.get("agarre_local", [0, 0, 0]))
        return Tb

    rclpy.init()
    node = PC.Pick()
    exe = MultiThreadedExecutor(num_threads=3)
    exe.add_node(node)
    threading.Thread(target=exe.spin, daemon=True).start()
    from rclpy.action import ActionClient
    from moveit_msgs.action import MoveGroup
    node.mg = ActionClient(node, MoveGroup, "move_action")
    node.mg.wait_for_server(timeout_sec=30)
    surf = CC.surface(sim, T_w_bf())
    surf["grosor"] = PL.get("grosor")
    CC.add_table(node, surf)
    time.sleep(1.0)

    BAJO = PL.get("modo") == "abajo"          # lugar bajo (mesa de la sala, sofá, cama: 0,37–0,40 m): dedos abajo
    st = {"pre": "preforma_pinza", "post": "pinza", "cierre": 0.0, "lean": -0.15, "knee": 0.0}
    if BAJO:                                   # torso inclinado (cadera y rodilla) como en pick_check
        st["lean"], st["knee"] = PL["posturas"][1]
    # pose base guardada de un lugar (config/pose_base_<lugar>.json: la que dejó Ervin con la teleoperación): torso,
    # brazo de la mano activa y el otro brazo; para la otra mano, en espejo
    f_pb = os.path.join(PKG, "config", f"pose_base_{a.lugar}.json")
    POSE_BASE = json.load(open(f_pb)) if os.path.exists(f_pb) else None
    if POSE_BASE:
        st["lean"], st["knee"] = POSE_BASE["HipPitch"], POSE_BASE["KneePitch"]
    # objeto alto: pose base más arriba (en «R»); lugar bajo: la calcula low_base() la primera vez
    base_q = BASE if PL.get("modo") == "abajo" else (BASE_ALTO if o_cfg["size"][2] > 0.08 else BASE)
    if POSE_BASE:                              # en nombres del brazo derecho (mirror la lleva al lado activo)
        base_q = unmirror(POSE_BASE["brazo"], POSE_BASE["lado"])
    # ruta enseñada (2026-11-26, Ervin: la ruta fija rozaba la mesa al subir el brazo desde el reposo): puntos de paso
    # del brazo, en nombres del brazo derecho, de config/ruta_inicial_<lugar>.json (teclas + y _)
    f_rt = os.path.join(PKG, "config", f"ruta_inicial_{a.lugar}.json")
    RUTA = json.load(open(f_rt))["puntos"] if os.path.exists(f_rt) else []
    width = o_cfg.get("ancho_agarre", min(o_cfg["size"]))   # banana: el diámetro, no el arco; botella: el cuerpo

    def hand_q():
        a_, b_ = G.joints(st["pre"], SIDE), G.joints(st["post"], SIDE)
        return {k: a_[k] + st["cierre"] * (b_[k] - a_[k]) for k in b_}

    def tcp():
        return G.contact(st["post"], SIDE, width, pre=st["pre"])[0]

    def fire(ctrl, jn, pts, dt):
        """trayectoria SIN esperar el resultado: el puente reemplaza la meta anterior del mismo controlador, así que
        cada tecla corrige el rumbo enseguida (esperar 0,4 s de simulación por tecla encolaba las pulsaciones)"""
        tr = JointTrajectory(joint_names=list(jn))
        for k_, q_ in enumerate(pts, 1):
            t_ = k_ * dt
            tr.points.append(JointTrajectoryPoint(positions=[float(v) for v in q_],
                                                  time_from_start=Duration(sec=int(t_), nanosec=int(t_ % 1 * 1e9))))
        node.ac[ctrl].send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))

    def send_hand(t=0.5, wait=False):
        q_ = hand_q()
        if wait:
            node.move(HAND, q_, t)
        else:
            fire(HAND, list(q_), [list(q_.values())], t)

    def pelvis():
        node.move("Pelvis", {"HipRoll": 0.0, "HipPitch": st["lean"], "KneePitch": st["knee"]}, 1.0)
        # el otro brazo, siempre colgando vertical con la inclinación nueva (pedido de Ervin, 2026-11-26)
        q_o = {n: v - (st["lean"] if n.endswith("ShoulderPitch") else 0.0) for n, v in rest[OTHER].items()}
        fire("LeftArm" if OTHER == "left_arm" else "RightArm", list(q_o), [list(q_o.values())], 0.8)

    def arm_state():
        q = node.joints()
        return q, [q[n] for n in names]

    def solve(p, R):
        q, x0 = arm_state()
        q = {**q, "HipPitch": st["lean"], "KneePitch": st["knee"]}
        kw = dict(up_axis=1, up_vec=R[:, 1], R_des=R, up_tol=math.pi, pos_tol=0.012, axis_perp=None)   # 12 mm: margen en el borde del alcance
        # una IK exitosa tarda ~10 ms; una que FALLA recorre todas sus semillas (~0,3 s cada intento con semillas al
        # azar): antes eran 12 arranques y el control se congelaba 2–4 s en el borde del alcance. Ahora: desde la pose
        # actual, primero exacta y después cediendo orientación; semillas al azar sólo si queda tiempo (tope 0,4 s)
        t0_ = time.time()
        x, info = IK.solve(q, tcp(), p, seeds=0, seed_x=x0, **kw)
        for w, sd in ((0.3, 0), (0.03, 0), (0.03, 2)):
            if x is not None or time.time() - t0_ > 0.4:
                break
            x, info = IK.solve(q, tcp(), p, seeds=sd, seed_x=x0, **{**kw, "w_R": w})
            if x is not None:
                info["relajada"] = w
        return x, info, q

    def pose_now():
        q, x0 = arm_state()
        T = IK.fk(x0, q)
        return T[:3, :3] @ tcp() + T[:3, 3], T[:3, :3]

    tgt = {"p": None, "R": None, "info": None}

    def go(p, R, t=0.3):
        if tgt["p"] is not None:            # ¿el brazo real sigue al objetivo anterior?
            lag = np.linalg.norm(pose_now()[0] - tgt["p"])
            if lag > 0.04:                  # más de 2 pasos grandes: algo traba al brazo
                print(f"\r  [lento] el brazo va {1000 * lag:.0f} mm detrás del objetivo anterior            ")
        t_ik = time.time()
        x, info, q = solve(p, R)
        t_ik = time.time() - t_ik
        if t_ik > 0.25:
            print(f"\r  [lento] IK {1000 * t_ik:.0f} ms" + (" (orientación cedida)" if info.get("relajada") else "")
                  + "            ")
        if x is None:
            print(f"\r  sin IK hacia {np.round(p, 3).tolist()} (error {1000 * info['pos_err_m']:.0f} mm)        ")
            return False
        fire(ARM, names, [list(x.values())], t)
        Ta = IK.fk(list(x.values()), q)
        if info.get("relajada"):            # la orientación lograda pasa a ser la pedida: no se acumula el error
            R = Ta[:3, :3]
        tgt["p"], tgt["R"], tgt["info"] = np.array(p), R, info
        dR = math.degrees(math.acos(np.clip((np.trace(Ta[:3, :3].T @ R) - 1) / 2, -1, 1)))
        To = T_obj()
        rel = kin.inv(To) @ np.vstack([np.c_[Ta[:3, :3], Ta[:3, :3] @ tcp() + Ta[:3, 3]], [0, 0, 0, 1]])
        print(f"\r  TCP en el objeto (mm) {np.round(1000 * rel[:3, 3]).astype(int).tolist()}  error de posición "
              f"{1000 * info['pos_err_m']:.0f} mm, de orientación {dR:.0f}°  | torso {st['lean']:+.2f} rodilla {st['knee']:+.2f}  "
              f"{st['pre']}→{st['post']} cierre {st['cierre']:.1f}        ", end="", flush=True)
        return True

    poses = json.load(open(a.poses)) if a.poses else None
    if poses is not None:                    # poses de la otra mano: espejadas (y y rumbo cambian de signo)
        espejo = poses.get("lado", "R") != a.lado
        poses = [{**ps, "y": -ps["y"], "rumbo": -ps["rumbo"]} if espejo else ps for ps in poses["poses"]]

    def place_object():
        """al azar en la zona de la mano activa, o (con --poses) la siguiente de la lista: x, y del punto de agarre
        y rumbo del eje x del objeto, en base_footprint"""
        sgn = -1 if SIDE == "R" else 1         # zona de la mano: derecha (y < 0) o izquierda (y > 0)
        Tw = T_w_bf()
        yaw_w = math.atan2(Tw[1, 0], Tw[0, 0])
        if poses:
            ps = poses[st.setdefault("n_pose", 0) % len(poses)]
            st["n_pose"] += 1
            r_ = ps["rumbo"]
            al = np.array(o_cfg.get("agarre_local", [0, 0, 0]))
            x, y = ps["x"] - (math.cos(r_) * al[0] - math.sin(r_) * al[1]), ps["y"] - (math.sin(r_) * al[0] + math.cos(r_) * al[1])
        else:
            zx, zy = (PL["zona"]["x"], PL["zona"]["y"]) if "zona" in PL else ((0.08, 0.12), (0.08, 0.25))
            if BAJO and o_cfg["size"][2] > 0.08:
                zx = (0.10, 0.14)          # botella en un lugar bajo: delante de la mano (ver low_base)
            x = PL["E"] + rng.uniform(*zx)
            y = sgn * rng.uniform(*zy)
            if a.objeto == "banana":    # rumbo del eje x de la banana como en las demostraciones (−0,35…0,35 rad al
                r_ = -sgn * rng.uniform(-0.2, 0.6)   # cerrar): con ±0,5 alrededor de 45° los agarres del GMM quedaban
            else:                                     # fuera de alcance; la izquierda, en espejo
                r_ = (-sgn * math.pi / 4 if a.objeto == "platano" else 0.0) + rng.uniform(-0.5, 0.5)
        p = Tw @ np.array([x, y, 0, 1.0])
        nonlocal obj
        # si el objeto perdió la dinámica (dynamicFlag 0: pasa al caerse o volcarse; desde ahí flota y los dedos no lo
        # mueven: la botella dio 0/3 así tras 9/10), se reemplaza por una copia, que vuelve a ser dinámica
        if sim.getProperty(obj, "dynamicFlag") == 0:
            new = sim.copyPasteObjects([obj], 0)[0]
            sim.removeObjects([obj])
            sim.setObjectAlias(new, a.objeto)
            obj = new
            print(f"\r  {a.objeto} sin dinámica → reemplazado por una copia            ")
        sim.setObjectParent(obj, -1, True)
        sim.setObjectInt32Param(obj, sim.shapeintparam_static, 0)
        sim.setObjectInt32Param(obj, sim.shapeintparam_respondable, 1)
        sim.setObjectPosition(obj, sim.handle_world, [p[0], p[1], PL["top"] + o_cfg["size"][2] / 2 + 0.002])
        sim.setObjectOrientation(obj, sim.handle_world, [0, 0, yaw_w + r_])
        sim.resetDynamicObject(obj)
        time.sleep(0.8)                         # que se asiente: altura de referencia sobre la mesa
        To_ = T_obj()
        st["z_mesa"] = float(To_[2, 3])
        st["colocada"] = {"x": float(To_[0, 3]), "y": float(To_[1, 3]), "rumbo": float(math.atan2(To_[1, 0], To_[0, 0]))}
        st["ultima"] = None
        st["sostenida_esta"] = False

    def clear_others():
        """los demás objetos de la escena (caja, bola, taza, …) quedaban en las zonas de las manos: al fondo de la mesa
        (x 0,85–1,0 m en base_footprint), en fila"""
        Tw = T_w_bf()
        yaw_w = math.atan2(Tw[1, 0], Tw[0, 0])
        k = 0
        for name, oc in BH.OBJECTS.items():
            h = sim.getObject(f"/{name}", {"noError": True})
            if name == a.objeto or h == -1:
                continue
            if PL.get("aparte") == "piso":   # lugares bajos: al piso, detrás del robot (los basureros están a ±0,36)
                p = Tw @ np.array([-0.55 - 0.15 * (k % 2), -0.1 + 0.2 * (k // 2), 0, 1.0])
                z0 = 0.0
            else:
                p = Tw @ np.array([0.78 + 0.12 * (k % 2), -0.55 + 0.16 * (k // 2), 0, 1.0])   # mesa hasta x 1,05
                z0 = PL["top"]
            sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], z0 + oc["size"][2] / 2 + 0.003])
            sim.setObjectOrientation(h, sim.handle_world, [0, 0, yaw_w])
            sim.resetDynamicObject(h)
            k += 1

    def start_pose():
        """mano abierta en preforma, 6 cm sobre el punto de agarre, palma vertical y pinza cruzando el eje del objeto
        (la misma lógica que pick_check: altura mínima de las yemas e inclinaciones del torso de LEANS; MoveIt)"""
        st["cierre"] = 0.0
        send_hand(0.8)
        To = T_obj()
        g = To[:3, 3].copy()
        g[2] = PL["top"] + max(o_cfg["size"][2] / 2, A.min_tcp_height(G, st["post"], SIDE, tcp()))
        axis = To[:3, 1].copy()
        axis[2] = 0
        axis /= np.linalg.norm(axis)
        why = []
        # primero con la pinza cruzando el eje del objeto; si no se alcanza, sólo la palma vertical encima (el
        # operador la orienta)
        for lean, ax in [(l_, axis) for l_ in PC.LEANS] + [(l_, None) for l_ in PC.LEANS]:
            q = {**node.joints(), "HipPitch": lean}
            cands = IK.solve(q, tcp(), g + [0, 0, PC.PRE_UP], up=G.up_sign(SIDE), seeds=14, up_tol=0.3,
                             axis_perp=ax, all_ok=True)
            for xg, _ in cands:
                ok, c = PC.valid(node, {**q, **xg, **hand_q()})
                if not ok:
                    why.append(("choque", c[:2]))
                    continue
                if abs(node.joints().get("HipPitch", 0) - lean) > 0.02:
                    st["lean"] = lean
                    pelvis()
                    time.sleep(1.0)
                code, _ = PC.plan_go(node, GROUP, xg)
                if code == 1:
                    p, R = pose_now()
                    go(p, R)
                    return True
                why.append(("moveit", code))
            if not cands:
                why.append(("sin_ik", lean))
        print(f"\r  no encontré una pose inicial sobre el objeto ({why}); objetivo {np.round(g, 3).tolist()}; prueba n            ")
        p, R = pose_now()
        tgt["p"], tgt["R"] = p, R
        return False

    def low_base():
        """pose base de un lugar bajo: dedos hacia abajo, TCP detrás de la zona de los objetos y por encima de la
        botella (de pie, 18 cm: su tapa queda a ~0,58 m): IK con la inclinación del torso del lugar"""
        sg = -1 if SIDE == "R" else 1
        q = {**node.joints(), "HipPitch": st["lean"], "KneePitch": st["knee"]}
        seed = [mirror(BASE, SIDE)[n] for n in names]
        alto = o_cfg["size"][2] > 0.08
        # objeto alto (botella): la mano más atrás (TCP en E − 0,04: las yemas quedan en x ≤ E + 0,04 y la botella se
        # coloca en E + 0,10…0,14); si no, sobre el borde
        # el TCP con los dedos abajo llega hasta ~0,58 m: con un asiento más alto (sofá con cojín, 0,48 m) la altura
        # sobre el asiento se recorta a lo alcanzable
        dxs = (-0.04, -0.02) if alto else (0.0, -0.03, 0.03)
        zs = [z for z in (0.16, 0.13, 0.10, 0.08) if PL["top"] + z <= 0.585] or [0.08]
        for dx, dz in [(dx, dz) for dz in zs for dx in dxs]:
            p = np.array([PL["E"] + dx, sg * 0.14, PL["top"] + dz])
            x, _ = IK.solve(q, tcp(), p, up_axis=0, up=-1.0, up_tol=0.3, seeds=6, seed_x=seed, pos_tol=0.008)
            if x is not None:
                print(f"\r  pose base del lugar bajo: TCP en {np.round(p, 3).tolist()}, dedos abajo            ")
                return unmirror(x, SIDE)
        print("\r  sin pose base con dedos abajo: se usa la de la mesa            ")
        return BASE

    def base_pose():
        """siempre la misma pose de partida: brazo extendido (BASE), mano abierta, torso por defecto"""
        nonlocal base_q
        if BAJO and base_q is BASE and not POSE_BASE:
            base_q = low_base()
        st["cierre"] = 0.0
        send_hand(0.8, wait=True)
        jn_ = node.joints()
        if abs(jn_.get("HipPitch", 0) - st["lean"]) > 0.02 or abs(jn_.get("KneePitch", 0) - st["knee"]) > 0.02:
            pelvis()
            time.sleep(1.0)
        # trayectoria fija por juntas (sin MoveIt). La mesa es un bloque macizo hasta 0,694 m que empieza en x 0,25 m
        # y la base de SAM está pegada a él: con el brazo colgando, doblar el codo choca con la cadera y subir el brazo
        # por delante traba la mano bajo el canto. Ruta: colgando → abducción al costado (fuera del bloque) → arriba
        # a la altura del hombro → al frente hasta BASE, siempre por encima de la mesa (dedos ≥ 0,77 m)
        pts = []
        if pose_now()[0][2] < PL["top"] + 0.03 and RUTA:  # mano baja y hay ruta enseñada: sus puntos de paso
            pts += [dict(w) for w in RUTA]
        elif pose_now()[0][2] < PL["top"] + 0.03:        # mano a la altura de la mesa o más abajo
            down = {**BASE, "RShoulderPitch": 1.45 - st["lean"], "RShoulderRoll": -0.1, "RElbowRoll": 0.1}
            side = {**down, "RShoulderRoll": -1.3}
            pts += [down, side, {**side, "RShoulderPitch": 0.0}]
        elif BAJO:                                       # lugar bajo: primero subir la mano en vertical (lo que
            p_, R_ = pose_now()                          # alcance) y después directo a la pose base; el punto
            for dz_ in (0.10, 0.06, 0.03):               # intermedio barría la botella de la cama
                x_, _, _ = solve(p_ + [0, 0, dz_], R_)
                if x_ is not None:
                    fire(ARM, names, [list(x_.values())], 0.8)
                    time.sleep(1.0)
                    break
        else:                                            # sobre la mesa: primero más arriba, después a BASE
            pts += [{**base_q, "RShoulderPitch": base_q["RShoulderPitch"] - 0.25}]
        pts += [base_q]                                  # objeto alto: directo a la variante alta (BASE lo golpearía)
        pts = [mirror(w, SIDE) for w in pts]
        node.traj(ARM, names, [[w[n] for n in names] for w in pts], 1.5)
        t0 = sim.getSimulationTime()                    # el puente puede ir más lento que el tiempo real
        while True:
            _, x1 = arm_state()
            bq = mirror(base_q, SIDE)
            err = max(abs(bq[n] - v) for n, v in zip(names, x1))
            if err < 0.03 or sim.getSimulationTime() > t0 + 6.0:
                break
            time.sleep(0.1)
        if err > 0.05:
            print(f"\r  el brazo no llegó a la pose base (error {err:.2f} rad: {dict(zip(names, np.round(x1, 2)))}); prueba 0 de nuevo        ")
        tgt["p"] = None                                  # el objetivo anterior ya no vale (sin aviso de atraso)
        p, R = pose_now()
        go(p, R)
        return True

    def record(sostenido, subida):
        To = T_obj()
        q, x0 = arm_state()
        T = IK.fk(x0, q)
        Th = np.vstack([np.c_[T[:3, :3], T[:3, :3] @ tcp() + T[:3, 3]], [0, 0, 0, 1]])
        rel = kin.inv(To) @ Th
        d = {"t": time.time(), "objeto": a.objeto, "lugar": a.lugar, "lado": SIDE,
             "obj_bf": [*map(float, To[:3, 3]), float(math.atan2(To[1, 1], To[0, 1]))],
             "tcp_obj": rel[:3, 3].tolist(), "R_obj": rel[:3, :3].tolist(), "brazo": dict(zip(names, map(float, x0))),
             "lean": st["lean"], "knee": st["knee"], "preforma": st["pre"], "postura": st["post"], "cierre": st["cierre"],
             "sostenido": bool(sostenido), "subida_mm": float(1000 * subida), "z_mesa": st["z_mesa"],
             "diametro": float(width), "variante": o_cfg.get("variante"), "colocada": st.get("colocada")}
        if st.get("pre_rel") is not None:        # relación mano–objeto ANTES de levantar (el agarre en sí)
            d["tcp_obj_pre"], d["R_obj_pre"] = st["pre_rel"][:3, 3].tolist(), st["pre_rel"][:3, :3].tolist()
            st["pre_rel"] = None
        if st.get("theta") is not None:
            d["theta"] = st["theta"]
        key = (tuple(np.round(1000 * rel[:3, 3]).astype(int)), tuple(np.round(1000 * To[:3, 3]).astype(int)), st["cierre"])
        if key == st.get("ultima"):
            print("\r  ya grabada (nada cambió desde la última): no se repite            ")
            return
        if st.get("sostenida_esta"):            # este objeto ya se grabó sostenido: una segunda l lo duplicaba
            print("\r  este objeto ya se grabó como SOSTENIDO: pasa al siguiente con n            ")
            return
        st["ultima"] = key
        st["sostenida_esta"] = bool(sostenido)
        if a.practica:
            print(f"\r  [práctica] {'SOSTENIDA' if sostenido else 'fallida'}, subió {1000 * subida:.0f} mm "
                  f"(no se grabó)            ")
            return
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        with open(a.out, "a") as f:
            f.write(json.dumps(d) + "\n")
        n = sum(1 for _ in open(a.out))
        print(f"\r  demostración grabada ({'SOSTENIDA' if sostenido else 'fallida'}, subió {1000 * subida:.0f} mm); "
              f"{n} en {a.out}            ")

    BIN_NAME = "basurero_der" if SIDE == "R" else "basurero_izq"
    motors = {n: sim.getObject(f"/Sam/{n}", {"noError": True}) for n in ("rightMotor", "leftMotor")}

    def turn_base(dpsi, t_total=4.0):
        """giro EN EL LUGAR de la base: rotación alrededor del punto medio del eje de las ruedas (lo que hace una base
        diferencial con las ruedas en sentidos opuestos). La base está fija (estática) para manipular, así que se
        mueve de forma cinemática en pasos de ~1,5°, y las ruedas giran lo que rodarían: ±dψ·(trocha/2)/radio."""
        M0 = np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        piv = (T_w_bf() @ np.array([*BH.GIRO["pivote"], 0, 1.0]))[:3]
        w0 = {n: sim.getJointPosition(h) for n, h in motors.items() if h != -1}
        n_ = max(2, int(abs(dpsi) / math.radians(1.5)))
        for k in range(1, n_ + 1):
            ang = dpsi * k / n_
            Rz = np.eye(4)
            Rz[:2, :2] = [[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]]
            Tp, Tm = np.eye(4), np.eye(4)
            Tp[:3, 3], Tm[:3, 3] = piv, -piv
            sim.setObjectMatrix(sam, sim.handle_world, (Tp @ Rz @ Tm @ M0)[:3, :].reshape(-1).tolist())
            roll = ang * 0.1655 / 0.0975
            for n, h in motors.items():
                if h != -1:
                    sim.setJointPosition(h, w0[n] + (roll if n == "rightMotor" else -roll))
            time.sleep(t_total / n_)
        return M0

    def drive_base(dist, t_total=3.0):
        """avance (dist > 0) o retroceso en línea recta de la base, a lo largo de su eje x; las dos ruedas giran
        igual: dist / radio. Cinemático, como turn_base."""
        M0 = np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        ex_ = T_w_bf()[:3, 0]
        w0 = {n: sim.getJointPosition(h) for n, h in motors.items() if h != -1}
        n_ = max(2, int(abs(dist) / 0.008))
        for k in range(1, n_ + 1):
            M = M0.copy()
            M[:3, 3] += ex_ * dist * k / n_
            sim.setObjectMatrix(sam, sim.handle_world, M[:3, :].reshape(-1).tolist())
            for n, h in motors.items():
                if h != -1:
                    sim.setJointPosition(h, w0[n] + dist * k / n_ / 0.0975)
            time.sleep(t_total / n_)

    def carry_pose(q):
        """mano cerca del cuerpo, alta y fuera de la mesa (x < 0,25 m): para girar sin barrer nada"""
        sg = -1 if SIDE == "R" else 1
        seed = arm_state()[1]
        for p in ((0.20, 0.20, 0.82), (0.18, 0.22, 0.80), (0.22, 0.24, 0.80), (0.16, 0.26, 0.80), (0.20, 0.28, 0.78)):
            x, _ = IK.solve(q, tcp(), np.array([p[0], sg * p[1], p[2]]), up_axis=1, up=G.up_sign(SIDE), up_tol=math.pi,
                            seeds=4, seed_x=seed, pos_tol=0.012)
            if x is not None:
                return [x[n] for n in names]
        return None

    def drop_in_bin(n_=None):
        """con el objeto sostenido: mano en pose de transporte → la base gira 90° hacia el basurero de ese lado → torso
        adelante y mano sobre el basurero → abrir → comprobar que cayó adentro → volver: mano arriba, giro de regreso
        (a la pose exacta de antes) y torso derecho."""
        sg = -1 if SIDE == "R" else 1
        p_, R_ = pose_now()                    # primero subir en vertical (10, 6 o 3 cm, lo que alcance): ir directo a
        for dz_ in (0.10, 0.06, 0.03):         # la pose de transporte desde abajo barría la zona de los objetos
            x_, _, _ = solve(p_ + [0, 0, dz_], R_)
            if x_ is not None:
                fire(ARM, names, [list(x_.values())], 0.8)
                time.sleep(1.0)
                break
        lean0, knee0 = st["lean"], st["knee"]
        st["lean"], st["knee"] = 0.0, 0.0
        pelvis()
        time.sleep(1.0)
        q = {**node.joints(), "HipPitch": 0.0, "KneePitch": 0.0}
        xc = carry_pose(q)
        if xc is None:
            print("\r  sin pose de transporte alcanzable            ")
            return None
        node.traj(ARM, names, [xc], 1.5)
        time.sleep(0.5)
        M0 = turn_base(sg * BH.GIRO["angulo"])
        time.sleep(0.3)
        drive_base(BH.GIRO["avance"])
        time.sleep(0.5)
        st["lean"] = BH.GIRO["torso"]
        pelvis()
        time.sleep(1.0)
        # sobre el CENTRO real del basurero (leído de la escena, ya con la base girada); 17 cm sobre la abertura
        hb = sim.getObject(f"/{BIN_NAME}")
        cb = (kin.inv(T_w_bf()) @ np.r_[sim.getObjectPosition(hb, sim.handle_world), 1])[:3]
        q = {**node.joints(), "HipPitch": st["lean"]}
        x, info = IK.solve(q, tcp(), np.array([cb[0], cb[1], BH.GIRO["suelta"][2]]), up_axis=1, up=G.up_sign(SIDE),
                           up_tol=math.pi, seeds=4, seed_x=xc, pos_tol=0.012)
        dentro = None
        if x is None:
            print(f"\r  sin IK sobre el basurero (error {1000 * info['pos_err_m']:.0f} mm)            ")
        else:
            node.traj(ARM, names, [[x[n] for n in names]], 1.5)
            time.sleep(0.6)
            st["cierre"] = 0.0
            send_hand(0.6, wait=True)
            time.sleep(1.5)
            Tb = kin.inv(T_w_bf()) @ np.vstack([np.array(sim.getObjectMatrix(hb, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
            o = kin.inv(Tb) @ np.r_[T_obj()[:3, 3], 1]           # objeto en el marco del basurero (centro)
            half = BH.BIN["lado"] / 2 - BH.BIN["pared"]
            dentro = bool(abs(o[0]) < half and abs(o[1]) < half and o[2] < BH.BIN["alto"] / 2)
            print(f"\r  {'EN EL BASURERO' if dentro else 'fuera del basurero'}: objeto a {np.round(o[:3], 3).tolist()} del centro   ")
            if n_ is not None:
                snap("4_basurero", n_, Tb[:3, 3] + [0, 0, 0.05])
        # regreso
        node.traj(ARM, names, [xc], 1.5)
        time.sleep(0.5)
        st["lean"] = 0.0
        pelvis()
        time.sleep(1.0)
        drive_base(-BH.GIRO["avance"])
        time.sleep(0.3)
        turn_base(-sg * BH.GIRO["angulo"])
        sim.setObjectMatrix(sam, sim.handle_world, M0[:3, :].reshape(-1).tolist())   # pose exacta de antes
        st["lean"], st["knee"] = lean0, knee0
        return dentro

    def lift_test():
        """sube 6 cm (si el brazo alcanza), espera 2 s y mide la altura del objeto SOBRE SU REPOSO EN LA MESA (no lo
        que subió en esta prueba: si ya estaba levantado a mano con r, también cuenta como sostenido)"""
        p, R = tgt["p"].copy(), tgt["R"]
        To, (q_, x_) = T_obj(), arm_state()
        Th_ = IK.fk(x_, q_)
        st["pre_rel"] = kin.inv(To) @ np.vstack([np.c_[Th_[:3, :3], Th_[:3, :3] @ tcp() + Th_[:3, 3]], [0, 0, 0, 1]])
        for k in (1, 2, 3):
            go(p + [0, 0, LIFT * k / 3], R, 0.5)
            time.sleep(0.6)
        t0 = sim.getSimulationTime()
        while sim.getSimulationTime() < t0 + 2.0:
            time.sleep(0.05)
        rise = T_obj()[2, 3] - st["z_mesa"]
        record(rise >= 0.7 * LIFT, rise)
        tgt["p"] = p + [0, 0, LIFT]

    def back_over():
        st["cierre"] = 0.0
        send_hand(0.6, wait=True)
        p, R = pose_now()
        go(p + [0, 0, 0.06], R, 0.8)
        time.sleep(0.9)
        base_pose()

    cams = {}

    def snap(tag, n_, g=None):
        """foto desde el frente y el costado del objeto (o del punto g), con sensores de visión propios"""
        if not a.fotos:
            return
        from PIL import Image
        Tw = T_w_bf()
        g = T_obj()[:3, 3] if g is None else np.asarray(g, float)
        side = 1 if g[1] > 0 else -1
        views = {"costado": [g[0] + 0.05, g[1] + 0.30 * side, g[2] + 0.06], "frente": [g[0] + 0.40, g[1], g[2] + 0.14]}
        if BAJO:                              # en el sofá la cámara de costado quedaba dentro del apoyabrazos
            views["costado"] = [g[0] - 0.12, g[1] + 0.22 * side, g[2] + 0.30]
        if tag.endswith("basurero"):          # el basurero: casi desde arriba (que se vea el fondo) y desde afuera
            views = {"arriba": [g[0] + 0.12, g[1] + 0.05 * side, g[2] + 0.80], "costado": [g[0] + 0.10, g[1] + 0.45 * side, g[2] + 0.55]}
        out = os.path.join(os.path.dirname(a.out), "fotos", os.path.splitext(os.path.basename(a.out))[0])
        os.makedirs(out, exist_ok=True)
        for vn, eye in views.items():
            if vn not in cams:
                cams[vn] = sim.createVisionSensor(1 | 2, [800, 600, 0, 0], [0.01, 3.0, math.radians(55), 0.1, 0, 0, 0, 0, 0, 0, 0])
            h = cams[vn]
            e, t = (Tw @ np.r_[eye, 1])[:3], (Tw @ np.r_[g, 1])[:3]
            z = (t - e) / np.linalg.norm(t - e)
            x = np.cross([0, 0, 1.0], z)
            x /= np.linalg.norm(x)
            M = np.c_[-x, -np.cross(z, x), z, e]
            sim.setObjectMatrix(h, sim.handle_world, M.reshape(-1).tolist())
            sim.handleVisionSensor(h)
            img, res = sim.getVisionSensorImg(h)
            Image.frombytes("RGB", (res[0], res[1]), bytes(img)).save(        # (sin voltear: con FLIP quedaba al revés)
                os.path.join(out, f"ensayo{n_ + 1:02d}_{tag}_{vn}.png"))

    def run_auto():
        """--auto: agarres muestreados del GMM de demostraciones, ejecutados solos: banana nueva, pose base, mano sobre
        el agarre (6 cm arriba) en pasos, bajada, cierre gradual, prueba de sostén (l). Se graban en auto_*.jsonl."""
        import demo_gmm as DG
        from scipy.spatial.transform import Rotation
        model = json.load(open(a.auto))
        a.out = os.path.join(os.path.dirname(a.out), f"auto_{os.path.splitext(os.path.basename(a.auto))[0]}"
                             f"{'_izq' if SIDE == 'L' else ''}.jsonl")
        res, res_bin = [], []
        def target(th, To):
            Trel = np.eye(4)
            Trel[:3, :3] = Rotation.from_rotvec([th["rx"], th["ry"], th["rz"]]).as_matrix()
            Trel[:3, 3] = [th["px"], th["py"], th["pz"]]
            Tf = np.eye(4)
            Tf[:3, :3], Tf[:3, 3] = DG.flat(To, o_cfg.get("simetrico", False)), To[:3, 3]   # marco plano (ver demo_gmm)
            Tg = Tf @ Trel
            return Tg[:3, 3], Tg[:3, :3]

        def plan(pg, Rg):
            """juntas para 6 cm sobre el agarre y para el agarre, con la orientación pedida (≤ 20°), la segunda sembrada
            con la primera (bajada corta en juntas). None si el brazo no lo alcanza."""
            q = {**node.joints(), "HipPitch": st["lean"], "KneePitch": st["knee"]}
            kw = dict(up_axis=1, up_vec=Rg[:, 1], R_des=Rg, up_tol=math.pi, pos_tol=0.008, axis_perp=None)
            seed, out = arm_state()[1], []
            # punto alto: 14 cm sobre el agarre si se alcanza (en los lugares bajos, con los dedos abajo, la mano no
            # sube tanto: se prueba 10 y 6 cm); después 6 cm (o 4) y el agarre
            alto = None
            for up in (PC.PRE_UP + 0.08, 0.10, PC.PRE_UP, 0.04):
                x, _ = IK.solve(q, tcp(), pg + [0, 0, up], seeds=4, seed_x=seed, **kw)
                if x is not None:
                    alto = up
                    break
            if alto is None:
                return None
            ups = sorted({alto, min(alto, PC.PRE_UP)}, reverse=True)
            for pp in [pg + [0, 0, u] for u in ups] + [pg]:
                x = None
                for sd, w in ((0, 1.0), (4, 1.0), (0, 0.3)):
                    x, _ = IK.solve(q, tcp(), pp, seeds=sd, seed_x=seed, **{**kw, "w_R": w})
                    if x is not None:
                        break
                if x is None:
                    return None
                Ta = IK.fk(list(x.values()), q)
                if math.degrees(math.acos(np.clip((np.trace(Ta[:3, :3].T @ Rg) - 1) / 2, -1, 1))) > 20:
                    return None
                out.append([x[n] for n in names])
                seed = out[-1]
            if len(out) == 2:                     # un solo punto alto: se repite (la ejecución espera tres)
                out = [out[0]] + out
            return out

        for n_ in range(a.ensayos):
            st["pre"], st["cierre"] = "preforma_pinza", 0.0
            base_pose()                           # PRIMERO la pose base: al volver al frente la mano barre la zona
            place_object()                        # de la banana (con Ø 5,25 cm la tiraba de la mesa)
            To = T_obj()
            js = None
            for k_ in range(30):                  # se descartan los agarres que el brazo no alcanza
                th = DG.sample(model, rng, a.escala, lado=SIDE)
                st["post"], st["lean"], st["knee"] = th["postura"], th["lean"], th.get("knee", st["knee"])
                pg, Rg = target(th, To)
                js = plan(pg, Rg)
                if js is not None:
                    break
            th["muestras"] = k_ + 1
            th["alcanzable"] = js is not None
            st["theta"] = th
            pelvis()
            time.sleep(0.8)
            ok = js is not None
            if ok:
                # en JUNTAS (sin IK paso a paso, que iba cediendo orientación y llegaba 30–45° torcida): primero a
                # 6 cm sobre el agarre, después la bajada interpolada en 12 pasos
                # primero 14 cm sobre el agarre (de la pose base directo a 6 cm, la trayectoria en juntas bajaba y
                # barría la banana fuera de la mesa), luego a 6 cm
                xhi, xpre, xg = np.array(js[0]), np.array(js[1]), np.array(js[2])
                node.traj(ARM, names, [list(xhi)], 1.5)
                node.traj(ARM, names, [list(xpre)], 1.0)
                time.sleep(0.5)
                print(f"\n  arriba (6 cm, sin contacto): juntas pedidas−reales {np.round(np.array(arm_state()[1]) - xpre, 2).tolist()}")
                node.traj(ARM, names, [list(xpre + (xg - xpre) * t_) for t_ in np.linspace(1 / 12, 1, 12)], 0.3)
                tgt["p"], tgt["R"] = pg, Rg
                time.sleep(0.8)
                snap("1_llegada", n_)
                pa, Ra = pose_now()
                qa, xa = arm_state()
                ea = math.degrees(math.acos(np.clip((np.trace(Ra.T @ Rg) - 1) / 2, -1, 1)))
                print(f"\n  llegada: TCP a {1000 * np.linalg.norm(pa - pg):.0f} mm del agarre ({np.round(1000 * (pa - pg)).astype(int).tolist()}),"
                      f" orientación a {ea:.0f}°; juntas pedidas−reales {np.round(np.array(xa) - xg, 2).tolist()};"
                      f" torso {qa.get('HipPitch', 0):+.2f} (pedido {st['lean']:+.2f}); objeto movido "
                      f"{1000 * np.linalg.norm(T_obj()[:3, 3] - To[:3, 3]):.0f} mm")
            time.sleep(0.6)
            # cierre gradual BAJANDO a la vez (como en las demostraciones: con el cierre a 0,1–0,6 se bajaba la mano
            # 2–4 cm, apretando la banana contra la mesa; cerrar quieto deja que los dedos resbalen por encima)
            for k2, c_ in enumerate(np.linspace(0.1, th["cierre"], 10)):
                st["cierre"] = float(c_)
                send_hand(0.3)
                if ok and a.bajar > 0:            # sin bajada (objetos altos) el brazo queda QUIETO en sus juntas: la
                    # IK de cada paso saltaba de rama en la cama (2026-11-26) y el brazo barría la botella al piso
                    go(pg + [0, 0, -a.bajar * min(1.0, (k2 + 1) / 6)], Rg, 0.3)
                time.sleep(0.35)
            time.sleep(0.8)
            snap("2_cerrada", n_)
            lift_test()
            snap("3_levantada", n_)
            lines = open(a.out).read().strip().split("\n")
            d = json.loads(lines[-1])
            res.append(d["sostenido"])
            if a.basurero and d["sostenido"]:
                d["en_basurero"] = drop_in_bin(n_)
                open(a.out, "w").write("\n".join(lines[:-1] + [json.dumps(d)]) + "\n")
                res_bin.append(bool(d["en_basurero"]))
            print(f"\n  ensayo {n_ + 1}/{a.ensayos}: {'SOSTENIDA' if d['sostenido'] else 'fallida'}"
                  f"{'' if ok else ' (la IK no alcanzó algún paso)'}; van {sum(res)}/{len(res)}")
            st["theta"], st["cierre"] = None, 0.0
            send_hand(0.6, wait=True)
            p_, R_ = pose_now()
            go(p_ + [0, 0, 0.06], R_, 0.6)
            time.sleep(0.8)
        print(f"\nRESULTADO: {sum(res)}/{len(res)} agarres sostenidos con {a.auto}"
              + (f"; en el basurero {sum(res_bin)}/{len(res_bin)} de los sostenidos" if a.basurero else ""))

    # inicio: brazos en reposo, torso, objeto, pose inicial
    clear_others()
    for g_ in (OTHER,):                      # el de la mano activa va directo a la pose base (base_pose elige la ruta)
        if POSE_BASE:                        # el otro brazo como en la pose guardada (espejado si cambia la mano)
            q_o = POSE_BASE["otro_brazo"] if POSE_BASE["lado"] == SIDE else mirror(unmirror(POSE_BASE["otro_brazo"], "L"), "R")
            node.traj("LeftArm" if g_ == "left_arm" else "RightArm", list(q_o), [list(q_o.values())], 2.0)
        else:
            CC.to_rest(node, g_, {n: v - (st["lean"] if n.endswith("ShoulderPitch") else 0.0)
                                  for n, v in rest[g_].items()})
    pelvis()
    if a.auto:
        run_auto()
        exe.shutdown()
        rclpy.try_shutdown()
        return
    print(__doc__.split("Teclas")[1].split("La orientación")[0])
    base_pose()
    place_object()                           # después de la pose base (ver run_auto)
    p_, R_ = pose_now()
    go(p_, R_)
    class Seq:
        """teclas de --teclas, una cada 0,3 s; al final, ESC"""
        def __init__(self, seq):
            self.seq = list(seq) + ["\x1b"]

        def __enter__(self):
            return self

        def __exit__(self, *a_):
            pass

        def get(self, timeout=0.1):
            time.sleep(0.3)
            return self.seq.pop(0)

    MOVE_KEYS = set("wsadrfqeikuo")

    def delta(k, p, R):
        big = k.isupper()
        k = k.lower()
        dp, da = STEP["pos"] * (4 if big else 1), STEP["ang"] * (3 if big else 1)
        moves = {"w": [dp, 0, 0], "s": [-dp, 0, 0], "a": [0, dp, 0], "d": [0, -dp, 0], "r": [0, 0, dp],
                 "f": [0, 0, -dp]}
        if k in moves:
            return p + np.array(moves[k]), R
        if k in "qe":
            return p, rot([0, 0, 1], da if k == "q" else -da) @ R
        if k in "ik":
            return p, R @ rot([0, 1, 0], da if k == "i" else -da)     # cabeceo: alrededor del eje y de la muñeca
        return p, R @ rot([1, 0, 0], da if k == "u" else -da)         # alabeo: alrededor de los dedos (x)

    pend = []
    with (Seq(a.teclas) if a.teclas is not None else Keys()) as kb:
        while True:
            k = pend.pop(0) if pend else kb.get()
            if k is None:
                continue
            if k.lower() in MOVE_KEYS:
                # las pulsaciones que llegaron mientras tanto se suman en UNA sola IK (no se encolan)
                p, R = tgt["p"], tgt["R"]
                if p is None:
                    p, R = pose_now()
                n_ = 1
                p, R = delta(k, p, R)
                while a.teclas is None:
                    k2 = kb.get(0)
                    if k2 is None:
                        break
                    if k2.lower() not in MOVE_KEYS:
                        pend.append(k2)
                        break
                    p, R = delta(k2, p, R)
                    n_ += 1
                if n_ > 1:
                    print(f"\r  ({n_} teclas juntas)            ", end="")
                go(p, R)
                continue
            if k == "\x1b":
                break
            big = k.isupper()
            k = k.lower()
            dp, da = STEP["pos"] * (4 if big else 1), STEP["ang"] * (3 if big else 1)
            p, R = tgt["p"], tgt["R"]
            if p is None:
                p, R = pose_now()
            moves = {"w": [dp, 0, 0], "s": [-dp, 0, 0], "a": [0, dp, 0], "d": [0, -dp, 0], "r": [0, 0, dp],
                     "f": [0, 0, -dp]}
            if k in moves:
                go(p + np.array(moves[k]), R)
            elif k in "qe":
                go(p, rot([0, 0, 1], da if k == "q" else -da) @ R)
            elif k in "ik":
                go(p, R @ rot([0, 1, 0], da if k == "i" else -da))     # cabeceo: alrededor del eje y de la muñeca
            elif k in "uo":
                go(p, R @ rot([1, 0, 0], da if k == "u" else -da))     # alabeo: alrededor de los dedos (x)
            elif k in "zx,.":
                # cadera (z/x) o rodillas (, más flexionadas, . menos): la mano se mueve CON el cuerpo (mantener el
                # objetivo fijo en el mundo hacía fallar la IK al bajar el cuerpo: el brazo no llega tan arriba)
                if k in "zx":
                    st["lean"] = float(np.clip(st["lean"] + (-0.05 if k == "z" else 0.05), -0.8 if BAJO else -0.5, 0.1))
                else:
                    st["knee"] = float(np.clip(st["knee"] + (-0.05 if k == "," else 0.05), -0.5, 0.5))
                pelvis()
                time.sleep(1.1)
                tgt["p"] = None
                p_, R_ = pose_now()
                go(p_, R_)
            elif k in PRES:
                st["pre"] = PRES[k]
                send_hand()
                go(p, R)
            elif k == "p":
                st["post"] = "fuerza" if st["post"] == "pinza" else "pinza"
                send_hand()
                go(p, R)
            elif k in "cv":
                st["cierre"] = float(np.clip(st["cierre"] + (0.1 if k == "c" else -0.1) * (3 if big else 1), 0, 1))
                send_hand(0.4)
                go(p, R)
            elif k == "l":
                if st["cierre"] < 0.3:      # l no cierra: con la mano abierta no hay agarre que medir
                    print(f"\r  la mano está abierta (cierre {st['cierre']:.1f}): ciérrala con c (o C) antes de l      ")
                else:
                    lift_test()
            elif k == "t":
                drop_in_bin()
            elif k == "+":             # punto de paso de la ruta reposo → pose base
                RUTA.append(unmirror(dict(zip(names, map(float, arm_state()[1]))), SIDE))
                json.dump({"lugar": a.lugar, "fuente": f"enseñada con + en la teleoperación ({time.strftime('%Y-%m-%d %H:%M')})",
                           "puntos": RUTA}, open(f_rt, "w"), indent=1)
                print(f"\r  punto de paso {len(RUTA)} guardado en {f_rt} (la ruta se usa con 0 desde el reposo)        ")
            elif k == "9":
                st["cierre"] = 0.0
                send_hand(0.6, wait=True)
                CC.to_rest(node, GROUP, {n: v - (st["lean"] if n.endswith("ShoulderPitch") else 0.0)
                                         for n, v in rest[GROUP].items()})
                tgt["p"] = None
                p_, R_ = pose_now()
                go(p_, R_)
            elif k == "_":
                RUTA.clear()
                if os.path.exists(f_rt):
                    os.rename(f_rt, f_rt + ".borrada")
                print("\r  ruta borrada: vuelve la ruta fija (costado → arriba → frente)        ")
            elif k == "*":             # guardar la postura actual como pose base de este lugar
                jn_ = node.joints()
                other = "L" if SIDE == "R" else "R"
                pb = {"lugar": a.lugar, "lado": SIDE, "fuente": f"guardada con * en la teleoperación ({time.strftime('%Y-%m-%d %H:%M')})",
                      "HipPitch": float(jn_.get("HipPitch", 0)), "KneePitch": float(jn_.get("KneePitch", 0)),
                      "brazo": {n: float(jn_[n]) for n in names},
                      "otro_brazo": {n: float(jn_[n]) for n in A.arm_joints(other)}}
                json.dump(pb, open(f_pb, "w"), indent=1)
                print(f"\r  pose base de {a.lugar} guardada en {f_pb} (se usa desde el próximo arranque y con 0)        ")
                POSE_BASE = pb
                base_q = unmirror(pb["brazo"], SIDE)
            elif k == "g":
                record(False, 0.0)
            elif k == "b":
                back_over()
            elif k == "n":
                st["cierre"] = 0.0
                send_hand(0.6, wait=True)
                p_, R_ = pose_now()
                go(p_ + [0, 0, 0.08], R_, 0.8)
                time.sleep(1.0)
                base_pose()
                place_object()                   # después de la pose base: la vuelta al frente barre la zona
                p_, R_ = pose_now()
                go(p_, R_)
            elif k == "j":
                start_pose()
            elif k == "0":
                base_pose()
            elif k == "h":
                print(__doc__.split("Teclas")[1].split("La orientación")[0])
    print("\nfin")
    exe.shutdown()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
