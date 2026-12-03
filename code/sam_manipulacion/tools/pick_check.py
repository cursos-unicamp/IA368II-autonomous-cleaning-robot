#!/usr/bin/env python3
"""Pick en un lugar de la casa (build_house_manip.PLACES) con la percepción de la cabeza: agarre de costado en la
mesa de la cocina (0,70 m) y con los dedos hacia abajo en los lugares bajos (mesa de la sala, sofá, cama: 0,38–0,40 m),
ver sam_manipulacion/agarre.py.

    ros2 launch sam_manipulacion bridge.launch.py casa:=true &  ros2 launch sam_manipulacion move_group.launch.py &
    ros2 run sam_manipulacion detector &
    python3 sam_manipulacion/tools/pick_check.py --objeto caja --reps 5 --out results/sam/pick/caja

Ciclo por repetición:
  0. reinicio: mano abierta, brazo a arms_down (MoveIt), torso inclinado (--lean), el objeto a una posición al azar
     en la zona alcanzable del brazo elegido;
  1. localizar: pide la clase en /sam/objetivo y espera la medición «estable» del detector (cabeza quieta y objeto
     centrado); error contra la verdad de la escena;
  2. IK propia (agarre.ArmIK): TCP de la postura cerrada en el punto de agarre, palma vertical; preagarre 6 cm
     encima (la mano baja con el objeto entre el índice y el pulgar);
  3. MoveIt planifica hasta el preagarre (barra y objeto en la escena de planificación), mano en preforma;
  4. bajar (trayectoria de juntas por IK, sin MoveIt: el objeto queda dentro de la mano);
  5. criterio (verdad, como el estricto de Gazebo): TCP a ≤ LAT_OK del punto de agarre real en el plano y a
     ≤ 1 cm de la altura pedida;
  6. cerrar. Con --agarre pegar (por defecto), sólo hasta que las yemas tocan el objeto y, si se cumple el
     criterio, PEGARLO a la palma (hijo estático: lo que hace DetachableJoint en Gazebo). Con --agarre fisico, la
     postura entera. Levantar LIFT: «levantado» si el objeto sube ≥ 70 % del recorrido;
  7. dejarlo: bajar, soltar, abrir, subir y brazo a arms_down.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Duration
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import agarre as A  # noqa: E402
from sam_manipulacion import kin  # noqa: E402
import build_house_manip as BH  # noqa: E402
import grasp_gmm as GM  # noqa: E402
import camera_check as CC  # noqa: E402

LAT_OK = 0.015
ALONG_OK = 0.03          # alargados: a lo largo del eje (la mano lo cruza)
LIFT = 0.06
PRE_UP = 0.06
# Escala de velocidad y aceleración de MoveIt (camera_check usaba 0,3). Con 0,8 las trayectorias duran ~1/3 y el
# brazo sigue llegando (tolerancia del puente 0,05 rad); --vel la cambia.
VEL = 0.8
# Holgura mínima de los dedos al bajar con los dedos abajo (agarre.down_clear). Los puntos de los dedos aproximan las
# mallas: con 2–4 mm la lata se volcó (mesa de la sala) o quedó trabada (cama); con la preforma siguiente hay 23 mm.
CLEAR_MIN = 0.008
NDRAW = 8          # θ por repetición con --explorar / --gmm
# Zona de prueba (base_footprint, respecto del borde E del lugar): donde el agarre de costado y su preagarre tienen
# IK con alguna de las inclinaciones LEANS. Izquierda y > 0; derecha, en espejo.
ZONE = {"x": (0.05, 0.11), "y": (0.05, 0.30)}   # mesa de la cocina (estudio de alcance del README); PLACES["zona"]
LEANS = (-0.15, 0.0, -0.3)                      # HipPitch a probar, en orden; PLACES["posturas"]: (HipPitch, KneePitch)
# Clase del detector para cada objeto de la escena (percepcion.classify es por tamaño: la taza, cerrada arriba, sale
# «caja»; la botella delgada y la de cintura, «botella_de_pie»)
CLASE = {"taza": "caja", "botella_delgada": "botella_de_pie", "cintura": "botella_de_pie", "lata": "botella_de_pie",
         "banana": "platano"}


class Pick(Node):
    def __init__(self):
        super().__init__("sam_pick_check")
        self.lock = threading.Lock()
        self.last = None
        self.q = {}
        self.create_subscription(String, "/sam/objetos", self._o, 5)
        self.create_subscription(JointState, "/pepper/joint_states", self._js, 10)
        self.tgt = self.create_publisher(String, "/sam/objetivo", 2)
        self.ac = {c: ActionClient(self, FollowJointTrajectory, f"/pepper/{c}_controller/follow_joint_trajectory")
                   for c in ("LeftArm", "RightArm", "Pelvis", "LeftHand", "RightHand")}

    def _o(self, m):
        with self.lock:
            self.last = json.loads(m.data)

    def _js(self, m):
        with self.lock:
            self.q.update(zip(m.name, m.position))

    def joints(self):
        with self.lock:
            return dict(self.q)

    def traj(self, ctrl, names, pts, dt):
        """Trayectoria de juntas: pts = lista de vectores, uno cada dt s."""
        ac = self.ac[ctrl]
        ac.wait_for_server(timeout_sec=10)
        tr = JointTrajectory(joint_names=list(names))
        for k, p in enumerate(pts, 1):
            t = k * dt
            tr.points.append(JointTrajectoryPoint(positions=[float(v) for v in p],
                                                  time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9))))
        f = ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))
        while not f.done():
            time.sleep(0.01)
        r = f.result().get_result_async()
        while not r.done():
            time.sleep(0.01)
        return r.result().result.error_code == 0

    def move(self, ctrl, q, t=2.0):
        return self.traj(ctrl, list(q), [list(q.values())], t)


def add_box(node, name, det):
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive
    co = CollisionObject(id=name, operation=CollisionObject.ADD if det else CollisionObject.REMOVE)
    co.header.frame_id = "base_footprint"
    if det:
        L, W, H = det["size"]
        c = det["center"]
        co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[max(L, 0.02) + 0.01, max(W, 0.02) + 0.01,
                                                                             max(H, 0.02) + 0.01])]
        co.primitive_poses = [Pose(position=Point(x=c[0], y=c[1], z=c[2]),
                                   orientation=Quaternion(z=math.sin(det["yaw"] / 2), w=math.cos(det["yaw"] / 2)))]
    ps = PlanningScene(is_diff=True)
    ps.world.collision_objects = [co]
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    cli.wait_for_service(timeout_sec=10)
    f = cli.call_async(ApplyPlanningScene.Request(scene=ps))
    while not f.done():
        time.sleep(0.01)


def plan_go(node, group, q):
    """Como camera_check.to_rest (meta de juntas, MoveIt planifica y ejecuta) pero devuelve también la trayectoria."""
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, RobotState
    req = MotionPlanRequest(group_name=group, num_planning_attempts=3, allowed_planning_time=5.0,
                            max_velocity_scaling_factor=VEL, max_acceleration_scaling_factor=VEL,
                            start_state=RobotState(is_diff=True),
                            goal_constraints=[Constraints(joint_constraints=[
                                JointConstraint(joint_name=n, position=float(v), tolerance_above=0.01,
                                                tolerance_below=0.01, weight=1.0) for n, v in q.items()])])
    f = node.mg.send_goal_async(MoveGroup.Goal(request=req))
    while not f.done():
        time.sleep(0.01)
    r = f.result().get_result_async()
    while not r.done():
        time.sleep(0.01)
    res = r.result().result
    return res.error_code.val, res.planned_trajectory.joint_trajectory


def run_reversed(node, ctrl, jt):
    """Ejecuta al revés una JointTrajectory (mismos puntos en orden inverso, mismos intervalos)."""
    if jt is None or not jt.points:
        return False
    T = jt.points[-1].time_from_start.sec + jt.points[-1].time_from_start.nanosec * 1e-9
    pts = []
    for p in reversed(jt.points[:-1]):
        t = T - (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9)
        pts.append(JointTrajectoryPoint(positions=list(p.positions),
                                        time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9))))
    ac = node.ac[ctrl]
    f = ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=list(jt.joint_names),
                                                                                 points=pts)))
    while not f.done():
        time.sleep(0.01)
    r = f.result().get_result_async()
    while not r.done():
        time.sleep(0.01)
    return r.result().result.error_code == 0


def retreat(node, side, ik, surf_top, edge_x, steps=6):
    """Saca la mano de encima de la superficie sin barrerla: sube la muñeca hasta surf_top + 0,15 y retrocede en
    línea recta hasta 10 cm detrás del borde (edge_x), en tramos de IK, girando los dedos hacia arriba.
    Devuelve True si llegó detrás del borde."""
    names = A.arm_joints(side)
    ctrl = "LeftArm" if side == "L" else "RightArm"
    q = node.joints()
    p = ik.fk([q[n] for n in names], q)[:3, 3].copy()
    if p[0] < edge_x - 0.05 or p[2] < surf_top - 0.05:
        return True                        # ya está detrás del borde o por debajo del tablero
    top = max(p[2], surf_top + 0.15)
    goals = [p + (np.array([p[0], p[1], top]) - p) * k / 2 for k in (1, 2)]
    back = np.array([edge_x - 0.10, p[1], top])
    goals += [goals[-1] + (back - goals[-1]) * k / steps for k in range(1, steps + 1)]
    xs, pts = [q[n] for n in names], []
    for tgt in goals:
        # dedos (x de la muñeca) hacia arriba: la mano (20 cm) queda sobre la muñeca y no por delante, sobre la mesa
        x, info = ik.solve(q, np.zeros(3), tgt, up=1.0, up_axis=0, seeds=0, seed_x=xs, up_tol=1.2, pos_tol=0.015)
        if x is None:
            x, info = ik.solve(q, np.zeros(3), tgt, up=1.0, up_axis=0, seeds=6, seed_x=xs, up_tol=1.2, pos_tol=0.015)
        if x is None:
            print(f"   retirada {side}: sin IK hacia {np.round(tgt, 3).tolist()} ({info['pos_err_m'] * 1000:.0f} mm)")
            break
        xs = list(x.values())
        pts.append(xs)
    if pts:
        node.traj(ctrl, names, pts, 0.6)
    return len(pts) == len(goals)


def safe_rest(node, group, q_rest, ik=None, surf_top=None, edge_x=None):
    """A reposo: primero saca la mano de encima de la superficie (retreat) y después MoveIt; sin plan, directo (la
    mano ya está detrás del borde, bajar no barre la mesa). Antes: directo de una vez (la mano apretaba contra la
    mesa y el brazo quedaba tendido encima) o doblando el codo (el antebrazo se trababa contra el torso)."""
    s = "L" if group == "left_arm" else "R"
    ok = True
    if ik is not None and edge_x is not None:
        ok = retreat(node, s, ik, surf_top, edge_x)
    code = CC.to_rest(node, group, q_rest, VEL)
    if code == 1:
        return True
    print(f"   reposo {group}: sin plan ({code}) tras retirada {'completa' if ok else 'INCOMPLETA'}; directo")
    node.move("LeftArm" if s == "L" else "RightArm", q_rest, 2.5)
    return False


def valid(node, q):
    """¿Es válido el estado q (choques) según move_group? Devuelve (bool, pares en contacto)."""
    from moveit_msgs.msg import RobotState
    from moveit_msgs.srv import GetStateValidity
    if not hasattr(node, "sv"):
        node.sv = node.create_client(GetStateValidity, "/check_state_validity")
        node.sv.wait_for_service(timeout_sec=10)
    req = GetStateValidity.Request()
    req.robot_state = RobotState(joint_state=JointState(name=list(q), position=[float(v) for v in q.values()]),
                                 is_diff=True)
    f = node.sv.call_async(req)
    while not f.done():
        time.sleep(0.01)
    r = f.result()
    return bool(r.valid), sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in r.contacts})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--objeto", default="caja", choices=list(BH.OBJECTS))
    ap.add_argument("--reps", type=int, default=5)
    ap.add_argument("--lugar", default="mesa_cocina", choices=list(BH.PLACES))
    ap.add_argument("--lean", type=float, default=-0.15, help="HipPitch de reposo (torso adelante)")
    ap.add_argument("--agarre", choices=["pegar", "fisico"], default="pegar",
                    help="pegar: cerrar hasta tocar y, si se cumple el criterio, pegar el objeto a la palma (como "
                         "DetachableJoint en Gazebo); fisico: cerrar la postura entera y ver si lo sostiene")
    ap.add_argument("--postura", choices=["auto", "pinza", "fuerza"], default="auto")
    ap.add_argument("--cierre", type=float, default=1.5, help="s para cerrar la mano")
    ap.add_argument("--lado", choices=["auto", "L", "R"], default="auto")
    ap.add_argument("--timeout", type=float, default=40.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--out", default=None)
    ap.add_argument("--fotos", action="store_true", help="fotos del agarre (cámara de diagnóstico) en --out")
    ap.add_argument("--vel", type=float, default=VEL, help="escala de velocidad de MoveIt")
    ap.add_argument("--explorar", action="store_true",
                    help="agarre físico con parámetros θ al azar (datos para el GMM, tools/grasp_gmm.py)")
    ap.add_argument("--gmm", default=None, help="agarre físico con θ muestreado del GMM (config de grasp_gmm.py fit)")
    ap.add_argument("--eps", type=float, default=0.15, help="con --gmm: fracción de θ al azar (exploración)")
    ap.add_argument("--sostener", type=float, default=2.0, help="s que debe sostener el objeto levantado")
    ap.add_argument("--friccion", type=float, default=None,
                    help="fricción de Bullet del objeto (0,5 por defecto; Bullet multiplica: con la mesa, 0,25)")
    ap.add_argument("--fijo", action="store_true", help="prueba: el objeto estático (no cede al cerrar)")
    ap.add_argument("--theta-fijo", default="{}", help='JSON con parámetros θ fijos, p. ej. \'{"du": 0, "dv": 0}\'')
    a = ap.parse_args()
    if a.explorar or a.gmm:
        a.agarre = "fisico"
    gmm_model = json.load(open(a.gmm)) if a.gmm else None
    globals()["VEL"] = a.vel
    PL = BH.PLACES[a.lugar]
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
    # Con el torso inclinado, los brazos colgando (arms_down es relativo al torso) se van hacia adelante y la mano
    # entra en la cara de la barra (una caja maciza hasta el piso, a 3 cm de la base): ShoulderPitch compensa la
    # inclinación y los brazos quedan verticales.
    modo = PL.get("modo", "costado")
    posturas = PL.get("posturas") or [(l, 0.0) for l in ((a.lean,) + tuple(x for x in LEANS if x != a.lean))]
    zone = PL.get("zona", ZONE)
    pelvis0 = posturas[0]
    # inclinación total del torso = −(HipPitch + KneePitch)
    rest = {g: {n: v - (sum(pelvis0) if n.endswith("ShoulderPitch") else 0.0) for n, v in q.items()}
            for g, q in rest.items()}
    urdf = kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf"))
    IK = {s: A.ArmIK(urdf, s) for s in "LR"}
    G = A.Grasp(PKG, urdf)
    sim = RemoteAPIClient(port=a.port).require("sim")
    sam = sim.getObject(ex["robot"])
    T_sbf = np.array(ex["T_sam_base_footprint"])
    palm = {s: sim.getObject(ex["manos"]["Left" if s == "L" else "Right"]["links"][f"{s.lower()}_ah_palm"]["body"]["coppelia"])
            for s in "LR"}

    def wait(dt):
        """Espera dt s de SIMULACIÓN (antes, time.sleep de reloj: con la simulación más rápida sobraba tiempo)."""
        t0 = sim.getSimulationTime()
        while sim.getSimulationTime() < t0 + dt:
            time.sleep(0.02)

    hand_shapes = {}
    for s_ in "LR":
        root = sim.getObject("/Sam/Amazing_Hand_" + ("Left" if s_ == "L" else "Right"))
        d = {}
        for h in sim.getObjectsInTree(root, sim.sceneobject_shape):
            if not sim.getObjectInt32Param(h, sim.shapeintparam_respondable):
                continue
            rel = sim.getObjectAlias(h, 1).split("Amazing_Hand_")[1].split("/", 1)
            rel = rel[1] if len(rel) > 1 else "palma"
            finger = ("medio" if "middle" in rel else "anular" if "ring" in rel else "pulgar" if "thumb" in rel
                      else "palma" if rel == "palma" else "indice")
            link = ("distal" if "distal" in rel else "proximal_sup" if "proximal_up" in rel else
                    "proximal" if "proximal" in rel else "")
            d[h] = f"{finger}_{link}".rstrip("_")
        hand_shapes[s_] = d

    def contacts(side, h_obj):
        """partes de la mano que tocan el objeto ahora (sim.checkCollision)"""
        return sorted(n for h, n in hand_shapes[side].items() if sim.checkCollision(h, h_obj)[0])

    def close_logged(hand, q, t, side):
        """cierra la mano (acción ROS en otro hilo) y registra los contactos con el objeto cada 0,1 s de simulación:
        {parte: [primer contacto (s desde que empieza a cerrar), en contacto al final]}"""
        done = threading.Event()
        threading.Thread(target=lambda: (node.move(hand, q, t), done.set()), daemon=True).start()
        t0, first, last = sim.getSimulationTime(), {}, []
        while not done.is_set() or sim.getSimulationTime() < t0 + t + 0.5:
            ts = sim.getSimulationTime()
            last = contacts(side, obj)
            for n in last:
                first.setdefault(n, round(ts - t0, 2))
            time.sleep(0.03)
            if done.is_set() and ts > t0 + t + 0.5:
                break
        out = {n: [first[n], n in last] for n in first}
        # contactos DINÁMICOS del objeto (los que generan fuerza en el motor de física), no la superposición geométrica
        dyn, k = {}, 0
        while True:
            ci = sim.getContactInfo(sim.handle_all, obj, k)
            if not ci or not ci[0]:
                break
            other = ci[0][0] if ci[0][1] == obj else ci[0][1]
            nm = sim.getObjectAlias(other, 1)
            dyn[nm] = round(dyn.get(nm, 0.0) + float(np.linalg.norm(ci[2][:3])), 3)
            k += 1
        m["contactos_dinamicos_N"] = dyn
        # al final: objetivo, posición real y par de cada junta de la mano (¿llegó al objetivo sin apretar?)
        js = {j["name"]: j for j in ex["manos"]["Left" if side == "L" else "Right"]["joints"]}
        m["juntas_mano"] = {}
        for jn_, v in q.items():
            if jn_ in js:
                h = sim.getObject(js[jn_]["coppelia"])
                sg = ex["signos"].get(jn_, 1)
                m["juntas_mano"][jn_] = [round(v, 3), round(sim.getJointPosition(h) * sg, 3),
                                         round(sim.getJointTargetPosition(h) * sg, 3), round(sim.getJointForce(h), 3)]
        return out

    def T_w_bf():
        return np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]]) @ T_sbf

    def truth(h):
        Tb = kin.inv(T_w_bf()) @ np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4),
                                             [0, 0, 0, 1]])
        return Tb

    def attach(h, side):
        """Pegar: hijo estático de la palma y SIN colisión mientras va pegado (sólido, los dedos al cerrar empujaban
        la mano y el objeto se corría con ella: la botella quedaba torcida al costado de la mano)."""
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
        sim.setObjectParent(h, palm[side], True)
        sim.resetDynamicObject(h)

    def detach(h):
        sim.setObjectParent(h, -1, True)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 0)
        sim.resetDynamicObject(h)

    cams = {}

    def snap(tag, g, rep):
        """Foto del agarre desde dos puntos (frente-costado y arriba), con un sensor de visión propio."""
        if not (a.fotos and a.out):
            return
        from PIL import Image
        Tw = T_w_bf()
        views = {"costado": ([g[0] + 0.05, g[1] + (0.30 if g[1] > 0 else -0.30), g[2] + 0.05]),
                 "frente": ([g[0] + 0.40, g[1], g[2] + 0.12])}
        for vn, eye in views.items():
            if vn not in cams:
                h = sim.createVisionSensor(1 | 2, [640, 480, 0, 0], [0.01, 2.0, math.radians(50), 0.1, 0, 0, 0, 0, 0, 0, 0])
                sim.setObjectAlias(h, f"diag_{vn}")
                cams[vn] = h
            h = cams[vn]
            e = (Tw @ np.r_[eye, 1])[:3]
            t = (Tw @ np.r_[g, 1])[:3]
            z = (t - e) / np.linalg.norm(t - e)
            x = np.cross([0, 0, 1.0], z)
            x /= np.linalg.norm(x)
            y = np.cross(z, x)
            M = np.c_[-x, -y, z, e]       # sensor de CoppeliaSim: mira a +z, imagen con x a la izquierda
            sim.setObjectMatrix(h, sim.handle_world, M.reshape(-1).tolist())
            sim.handleVisionSensor(h)
            img, res = sim.getVisionSensorImg(h)
            im = Image.frombytes("RGB", (res[0], res[1]), bytes(img)).transpose(Image.FLIP_TOP_BOTTOM)
            os.makedirs(os.path.join(a.out, "fotos"), exist_ok=True)
            im.save(os.path.join(a.out, "fotos", f"rep{rep}_{tag}_{vn}.png"))

    obj = sim.getObject(f"/{a.objeto}")
    others = [sim.getObject(f"/{n}") for n in PL.get("objetos", BH.OBJECTS) if n != a.objeto]
    o_cfg = BH.OBJECTS[a.objeto]
    rclpy.init()
    node = Pick()
    exe = MultiThreadedExecutor(num_threads=3)
    exe.add_node(node)
    th = threading.Thread(target=exe.spin, daemon=True)
    th.start()
    from moveit_msgs.action import MoveGroup
    node.mg = ActionClient(node, MoveGroup, "move_action")
    node.mg.wait_for_server(timeout_sec=30)
    surf = CC.surface(sim, T_w_bf())
    surf["grosor"] = PL.get("grosor")
    CC.add_table(node, surf)
    rng = np.random.default_rng(a.seed)
    # los otros objetos, fuera del camino: al fondo de la mesa o, en los lugares chicos (sofá), al piso detrás de SAM
    Tw = T_w_bf()
    for k, h in enumerate(others):
        hz = BH.OBJECTS[sim.getObjectAlias(h, 0)]["size"][2] / 2 + 0.002
        if PL.get("aparte") == "piso":
            p, z = Tw @ np.array([-0.60, -0.45 + 0.18 * k, 0, 1.0]), hz
        else:
            p, z = Tw @ np.array([PL["E"] + 0.50, -0.45 + 0.18 * k, 0, 1.0]), PL["top"] + hz
        sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], z])
        sim.setObjectOrientation(h, sim.handle_world, [0, 0, math.atan2(Tw[1, 0], Tw[0, 0])])
        sim.resetDynamicObject(h)
    rows = []
    for rep in range(a.reps):
        m = {"rep": rep, "objeto": a.objeto}
        log = []
        side = a.lado if a.lado != "auto" else ("L" if rep % 2 == 0 else "R")
        arm, hand = ("LeftArm", "LeftHand") if side == "L" else ("RightArm", "RightHand")
        group = "left_arm" if side == "L" else "right_arm"
        names = A.arm_joints(side)
        m["lado"] = side
        # 0. reinicio
        detach(obj) if sim.getObjectParent(obj) != -1 else None
        # si el objeto perdió la dinámica (dynamicFlag 0: pasó con la botella tras caerse de la mesa; desde ahí
        # flotaba, no la movían los dedos ni la gravedad, y resetDynamicObject no la recupera), se reemplaza por una
        # copia, que vuelve a ser dinámica
        if sim.getProperty(obj, "dynamicFlag") == 0:
            new = sim.copyPasteObjects([obj], 0)[0]
            sim.removeObjects([obj])
            sim.setObjectAlias(new, a.objeto)
            obj = new
            m["dinamica_reactivada"] = True
            print(f"rep {rep}: {a.objeto} sin dinámica → reemplazado por una copia")
        node.move(hand, G.joints("abierta", side), 1.0)
        for g in ("left_arm", "right_arm"):
            safe_rest(node, g, rest[g], IK['L' if g == 'left_arm' else 'R'], surf['top'], PL['E'])
        jn = node.joints()
        if abs(jn.get("HipPitch", 0.0) - pelvis0[0]) > 0.02 or abs(jn.get("KneePitch", 0.0) - pelvis0[1]) > 0.02:
            node.move("Pelvis", {"HipRoll": 0.0, "HipPitch": pelvis0[0], "KneePitch": pelvis0[1]}, 2.0)
        if a.fijo:
            # prueba: objeto estático (con colisión) para ver si los dedos llegan a apretar contra algo que no cede
            sim.setObjectInt32Param(obj, sim.shapeintparam_static, 1)
            sim.resetDynamicObject(obj)
        if a.friccion is not None:
            sim.setEngineFloatParam(sim.bullet_body_friction, obj, a.friccion)
            sim.resetDynamicObject(obj)
        sgn = 1 if side == "L" else -1
        ori = A.orientation(G, side, modo)
        x = PL["E"] + rng.uniform(*zone["x"])
        y = sgn * rng.uniform(*zone["y"])
        p = T_w_bf() @ np.array([x, y, 0, 1.0])
        yaw_w = math.atan2(T_w_bf()[1, 0], T_w_bf()[0, 0])
        # el plátano en diagonal hacia el centro (eje a +45° frente al brazo izquierdo, −45° frente al derecho) ±15°:
        # la pinza de costado sólo lo cruza en esa orientación (estudio de alcance, README); el eje del prisma es su y
        rot = (-sgn * math.pi / 4 if a.objeto in ("platano", "banana") else 0.0) + rng.uniform(-0.26, 0.26)
        sim.setObjectPosition(obj, sim.handle_world, [p[0], p[1], PL["top"] + o_cfg["size"][2] / 2 + 0.002])
        sim.setObjectOrientation(obj, sim.handle_world, [0, 0, yaw_w + rot])
        sim.resetDynamicObject(obj)
        wait(1.5)
        # 1. localizar
        clase = CLASE.get(a.objeto, a.objeto)
        node.tgt.publish(String(data=clase))
        t0, t_req, got = time.time(), sim.getSimulationTime(), None
        while time.time() - t0 < a.timeout:
            time.sleep(0.3)
            with node.lock:
                mm = node.last
            if mm and mm.get("objetivo_pedido") == clase and mm["stamp"] > t_req + 0.5 and mm["estable"] \
                    and mm["objetivo"] is not None:
                got = mm
                break
        Tt = truth(obj)
        # punto de agarre real: centro de la cara de arriba del cuerpo (la taza: sin el asa, `agarre_local`)
        top_true = Tt[:3, 3] + Tt[:3, :3] @ np.array(o_cfg.get("agarre_local", [0, 0, 0])) + [0, 0, o_cfg["size"][2] / 2]
        if got is None:
            rows.append({**m, "fallo": "localizar"})
            print(f"rep {rep}: sin detección estable")
            continue
        det = got["objetos"][got["objetivo"]]
        m["clase"] = det["kind"]
        m["det_err_xy_mm"] = 1000 * math.dist(det["grasp"][:2], top_true[:2])
        surf_top = got["superficie"]["top"] if isinstance(got.get("superficie"), dict) else surf["top"]
        g, post = A.object_grasp_point(det, surf_top)
        post = post if a.postura == "auto" else a.postura
        m["postura"] = post
        # 2. IK
        q0 = node.joints()
        # TCP = donde las yemas tocan un objeto de este ancho (agarre.Grasp.contact), no el de la postura cerrada
        width = min(det["size"][:2]) if post == "pinza" else max(det["size"][:2])
        # dedos abajo: preforma de la pinza si el objeto cabe entre el índice y el eje (índice a 41 mm del TCP,
        # yema de 8 mm); si no, la preforma más abierta (agarre.Grasp.joints «preforma_abajo»)
        # opciones de agarre: de costado, una; con los dedos abajo, una por preforma (de la más cerrada a la más
        # abierta), y se queda la primera cuya pose real (IK) deja los dedos fuera del objeto al bajar
        theta, hk = None, {}
        if modo == "abajo" and (a.explorar or gmm_model):
            # agarre con parámetros θ (GMM o al azar): hasta NDRAW θ; se ejecuta el primero con IK y holgura (un θ
            # imposible no gasta la repetición). Cada uno impone el rumbo de la mano
            width = max(det["size"][:2])
            c_obj = [width, det["size"][2]]
            m["c"] = c_obj
            opts = []
            for _ in range(NDRAW):
                tv = GM.sample(gmm_model, c_obj, rng, a.eps) if gmm_model else {**GM.sample_uniform(rng),
                                                                             "origen": "azar"}
                tv.update(json.loads(a.theta_fijo))
                ts = GM.to_side(tv, side)
                tcp_t, s_t, qt_t = G.contact(ts["post"], side, width, pre=ts["pre"])
                tilt = ts.get("tilt", 0.0)
                # inclinada, la mano baja más (la altura real de los dedos se revisa con la pose de la IK)
                zmin = A.min_tcp_height(G, ts["post"], side, tcp_t, modo="abajo", pre=ts["pre"]) * math.cos(tilt)
                z_t = min(max(g[2] - surf_top + ts["dz"], zmin), det["size"][2] - 0.01)
                if z_t < zmin:
                    continue                                   # el TCP quedaría sobre el objeto
                hv = np.array([math.cos(ts["yaw"]), math.sin(ts["yaw"])])
                gxy = np.array(det["grasp"][:2]) + ts["du"] * hv + ts["dv"] * np.array([-hv[1], hv[0]])
                d = np.array([math.sin(tilt) * hv[0], math.sin(tilt) * hv[1], -math.cos(tilt)])   # dedos
                opts.append({"pre": ts["pre"], "tcp": tcp_t, "s": s_t, "q_touch": qt_t, "z": z_t, "theta": tv,
                             "post": ts["post"], "gxy": gxy, "ori": {"up_axis": 0, "up_vec": d},
                             "hk": {"heading": ts["yaw"], "w_heading": 1.0, "heading_axis": 2, "heading_tol": 0.4}})
        elif modo == "abajo":
            post = "pinza"
            width = max(det["size"][:2])
            opts = A.down_options(G, side, width, det["size"][2], g[2] - surf_top)
        else:
            tcp_c, s_c, qt_c = G.contact(post, side, width, pre=A.PREFORM[post])
            opts = [{"pre": A.PREFORM[post], "tcp": tcp_c, "s": s_c, "q_touch": qt_c,
                     "z": max(g[2] - surf_top, A.min_tcp_height(G, post, side, tcp_c))}]
        m["postura"] = post
        axis = None
        if det.get("elongated"):
            axis = np.array([math.cos(det["yaw"]), math.sin(det["yaw"]), 0.0])
        # objeto como cilindro para la holgura (alto medido + 1,5 cm: la base queda tapada por el borde)
        obj_r, obj_top = width / 2, surf_top + det["size"][2] + 0.015
        x_g = x_p = None
        why, m["ik_candidatos"] = [], 0
        lean = knee = None
        pose_ok = {}
        ori0 = ori
        for op_i, op in enumerate(opts):
            pre_name, tcp, s_contact, q_touch = op["pre"], op["tcp"], op["s"], op["q_touch"]
            q_pre = G.joints(pre_name, side)
            g[2] = surf_top + op["z"]
            hk = op.get("hk", {})
            ori = op.get("ori", ori0)
            if "gxy" in op:
                g[:2] = op["gxy"]
                post = op["post"]
            pre = g + [0, 0, PRE_UP]
            # inclinación del torso: la primera de las posturas con IK válida
            for lean, knee in posturas:
                q0 = {**node.joints(), "HipPitch": lean, "KneePitch": knee}
                jn = node.joints()
                if abs(jn.get("HipPitch", 0) - lean) > 0.02 or abs(jn.get("KneePitch", 0) - knee) > 0.02:
                    # el cambio de postura se ejecuta directo (sin MoveIt): con el objeto en la escena, ¿choca el cuerpo
                    # con los brazos donde están? (cadera −0,7 y rodilla −0,2 barrieron la lata fuera de la cama)
                    if (lean, knee) not in pose_ok:
                        add_box(node, "objeto", det)
                        pose_ok[(lean, knee)] = valid(node, q0)
                        add_box(node, "objeto", None)
                    if not pose_ok[(lean, knee)][0]:
                        why.append(("postura", (lean, knee), pose_ok[(lean, knee)][1]))
                        continue
                cands = IK[side].solve(q0, tcp, g, **ori, **hk, seeds=14, up_tol=0.3, axis_perp=axis, all_ok=True)
                m["ik_candidatos"] += len(cands)
                for xg, info in cands:
                    if modo == "abajo":
                        hg = A.down_clear(G, IK[side], q0, xg, side, q_pre, det["grasp"][:2], obj_r, surf_top + 0.005,
                                          obj_top, pre_up=PRE_UP)
                        if hg < CLEAR_MIN:
                            why.append(("dedos_en_objeto", pre_name, round(1000 * hg)))
                            continue
                        m["holgura_mm"] = 1000 * hg
                        if "theta" in op:
                            # ningún dedo a < 8 mm de la superficie, de la preforma al cierre (con la pose real)
                            Tg = IK[side].fk(list(xg.values()), q0)
                            qcl = G.joints(op["post"], side)
                            low = min(float(np.min((A.finger_points(G, {k: q_pre[k] + f * (qcl[k] - q_pre[k])
                                                                         for k in qcl}, side) @ Tg[:3, :3].T
                                                    + Tg[:3, 3])[:, 2])) for f in (0.0, 0.5, 1.0))
                            if low < surf_top + 0.008:
                                why.append(("dedos_en_superficie", pre_name, round(1000 * (low - surf_top))))
                                continue
                    okg, cg = valid(node, {**q0, **xg, **q_touch})     # mano como al tocar el objeto
                    if not okg:
                        why.append(("agarre", lean, cg))
                        continue
                    xp, info_p = IK[side].solve(q0, tcp, pre, **ori, **hk, seeds=2, up_tol=0.3, axis_perp=axis,
                                                seed_x=list(xg.values()))
                    if xp is None:
                        why.append(("preagarre_ik", lean, None))
                        continue
                    okp, cp = valid(node, {**q0, **xp, **q_pre})
                    if not okp:
                        why.append(("preagarre", lean, cp))
                        continue
                    x_g, x_p, m["ik_agarre"] = xg, xp, info
                    break
                if x_g is not None:
                    break
            if x_g is not None:
                break
        if not opts:
            rows.append({**m, "fallo": "sin_preforma", "tamano": det["size"]})
            print(f"rep {rep} {side}: ninguna preforma deja el TCP bajo la cima ({det['size']})")
            continue
        m["preforma"] = pre_name
        if x_g is not None and "theta" in op:
            theta = op["theta"]
            m["theta"], m["postura"] = theta, post
            m["theta_probados"] = op_i + 1
        m["agarre_z_sobre_sup_mm"] = 1000 * (g[2] - surf_top)
        m["ancho_m"], m["cierre_contacto"] = width, s_contact
        m["lean"], m["knee"] = lean, knee
        m["desplazamiento_mm"] = {}

        def moved(tag):
            """cuánto se movió el objeto desde que se localizó, por fase (para ver qué lo empuja)"""
            m["desplazamiento_mm"][tag] = round(1000 * math.dist(truth(obj)[:2, 3], Tt[:2, 3]), 1)
        jn = node.joints()
        if x_g is not None and (abs(jn.get("HipPitch", 0.0) - lean) > 0.02 or abs(jn.get("KneePitch", 0.0) - knee) > 0.02):
            node.move("Pelvis", {"HipRoll": 0.0, "HipPitch": lean, "KneePitch": knee}, 1.5)
            wait(1.0)              # que move_group vea el torso nuevo antes de planificar (si no: plan inválido, −2)
            moved("postura")
            q0 = {**node.joints(), "HipPitch": lean, "KneePitch": knee}
        if x_g is None:
            rows.append({**m, "fallo": "ik", "ik_rechazos": why})
            print(f"rep {rep} {side}: sin IK válida ({m['ik_candidatos']} candidatos: {why[:3]}) meta {np.round(g, 3).tolist()}"
                  f" HipPitch {q0.get('HipPitch', 0):.2f}")
            continue
        # 3. preagarre con MoveIt (barra + objeto)
        add_box(node, "objeto", det)
        node.move(hand, q_pre, 1.0)
        moved("preforma")
        for _ in range(3):
            code, ida = plan_go(node, group, x_p)
            log.append(("preagarre", code))
            if code == 1:
                break
        if code != 1:
            m["preagarre_meta_valida"], m["preagarre_choques"] = valid(node, {**node.joints(), **x_p})
            m["inicio_valido"], m["inicio_choques"] = valid(node, node.joints())
        add_box(node, "objeto", None)
        moved("preagarre")
        if code != 1:
            rows.append({**m, "fallo": "preagarre", "codigo": code})
            print(f"rep {rep} {side}: brazo {[round(node.joints()[n], 2) for n in names]} HipPitch "
                  f"{node.joints().get('HipPitch', 0):.2f}")
            print(f"rep {rep} {side}: preagarre sin plan ({code}); meta válida {m['preagarre_meta_valida']} "
                  f"{m['preagarre_choques']}, inicio válido {m['inicio_valido']} {m['inicio_choques']}")
            safe_rest(node, group, rest[group], IK[side], surf['top'], PL['E'])
            continue
        # 4. bajar por IK (5 pasos, cada uno sembrado con el anterior) y cerrar
        seq, xs = [], list(x_p.values())
        for k in range(1, 6):
            tgt = pre + (g - pre) * k / 5
            xk, _ = IK[side].solve(q0, tcp, tgt, **ori, **hk, seeds=0, up_tol=0.3, axis_perp=axis, seed_x=xs)
            xk = xk or x_g
            xs = list(xk.values())
            seq.append(xs)
        node.traj(arm, names, seq, 0.5)
        wait(0.5)
        moved("bajada")
        snap("1_bajada", g, rep)
        m["empuje_bajar_mm"] = 1000 * math.dist(truth(obj)[:2, 3], top_true[:2])
        qn = node.joints()
        Tw_ = IK[side].fk([qn[n] for n in names], qn)
        tcp_b = Tw_[:3, :3] @ tcp + Tw_[:3, 3]
        # contra el objeto DESPUÉS de bajar (si la mano lo empujó o lo volteó, no cuenta): antes se comparaba con la
        # posición inicial y una botella volteada al bajar pasaba el criterio y se pegaba acostada
        Tn = truth(obj)
        top_now = Tn[:3, 3] + Tn[:3, :3] @ np.array(o_cfg.get("agarre_local", [0, 0, 0])) + Tn[:3, 2] * o_cfg["size"][2] / 2
        m["tcp_err_xy_inicial_mm"] = 1000 * math.dist(tcp_b[:2], top_true[:2])
        m["tcp_err_xy_mm"] = 1000 * math.dist(tcp_b[:2], top_now[:2])
        m["inclinacion_deg"] = math.degrees(math.acos(min(1.0, abs(Tn[2, 2]))))
        m["tcp_err_z_mm"] = 1000 * (tcp_b[2] - g[2])
        crit = {"centrado": m["tcp_err_xy_mm"] <= 1000 * LAT_OK, "altura": abs(m["tcp_err_z_mm"]) <= 10.0,
                "de_pie": m["inclinacion_deg"] <= 10.0 or o_cfg.get("shape") == "sphere"}
        if det.get("elongated"):
            # alargados (como en Gazebo): perpendicular al eje ≤ LAT_OK, a lo largo ≤ ALONG_OK
            ax_t = truth(obj)[:3, 1][:2]                     # eje largo = y local del prisma
            ax_t /= np.linalg.norm(ax_t)
            d = tcp_b[:2] - top_now[:2]
            m["tcp_err_perp_mm"] = 1000 * abs(d @ np.array([-ax_t[1], ax_t[0]]))
            m["tcp_err_along_mm"] = 1000 * abs(d @ ax_t)
            crit["centrado"] = m["tcp_err_perp_mm"] <= 1000 * LAT_OK and m["tcp_err_along_mm"] <= 1000 * ALONG_OK
        m["criterio"] = crit
        m["criterio_ok"] = all(crit.values())
        z0 = truth(obj)[2, 3]
        m["pegado"] = False
        if a.agarre == "fisico" and theta is not None:
            # apriete a: de la postura de contacto (0) a la postura cerrada (1); el control de posición empuja con
            # más fuerza cuanto más lejos queda el objetivo de donde el objeto frena los dedos
            qc = G.joints(post, side)
            q_fin = {k: q_touch[k] + theta["a"] * (qc[k] - q_touch[k]) for k in qc}
            if theta.get("orden") == "pared":
                # pared: índice, medio y anular SÓLO hasta el contacto predicho (no empujan), pulgar en la preforma;
                # después el pulgar aprieta el objeto contra esa pared (con los dedos más allá del contacto, el
                # objeto se iba hacia el lado abierto del pulgar)
                node.move(hand, {k: (q_pre[k] if "Thumb" in k else q_touch[k]) for k in q_fin}, a.cierre)
                q_fin = {k: (v if "Thumb" in k else q_touch[k] + 0.3 * (qc[k] - q_touch[k])) for k, v in q_fin.items()}
            elif theta.get("orden") == "dedos_primero":
                # cierre en secuencia: índice, medio y anular hasta su objetivo (quedan de pared) con el pulgar en la
                # preforma; después el pulgar aprieta el objeto contra ellos. Cerrando todo a la vez el pulgar llegaba
                # primero y empujaba el objeto (los cilindros se corrían 30–150 mm y nunca quedaban entre los dos)
                node.move(hand, {k: (q_pre[k] if "Thumb" in k else v) for k, v in q_fin.items()}, a.cierre)
            m["contactos"] = close_logged(hand, q_fin, a.cierre, side)
        elif a.agarre == "fisico":
            m["contactos"] = close_logged(hand, G.joints(post, side), a.cierre, side)
        else:
            # pegar: con el criterio cumplido se pega ANTES de cerrar (cerrando primero, la bola salía disparada y
            # se pegaba a 26 cm de la mano); después se cierra sólo hasta que las yemas lo tocan
            # (agarre.Grasp.contact). El objeto pegado es estático: los dedos se detienen en él.
            if m["criterio_ok"]:
                attach(obj, side)
                m["pegado"] = True
            node.move(hand, q_touch, a.cierre)
        wait(1.0)
        snap("2_cerrada", g, rep)
        # par de cada junta de la mano tras cerrar (N·m; tope 0,5): ¿aprieta o no llega a tocar?
        m["par_dedos"] = {j["name"]: round(abs(sim.getJointForce(sim.getObject(j["coppelia"]))), 3)
                          for j in ex["manos"]["Left" if side == "L" else "Right"]["joints"]}
        Tt = truth(obj)
        m["obj_desplazado_mm"] = 1000 * math.dist(Tt[:2, 3], top_true[:2])
        # 6. levantar
        qn = node.joints()
        up_seq = []
        xs = [qn[n] for n in names]
        for k in range(1, 4):
            xk, _ = IK[side].solve(qn, tcp, g + [0, 0, LIFT * k / 3], **ori, **hk, seeds=0, up_tol=0.3,
                                   axis_perp=axis, seed_x=xs)
            if xk is None:
                # sin solución cerca de la anterior: con semillas al azar (la botella en el sofá subió sólo 40 mm)
                xk, _ = IK[side].solve(qn, tcp, g + [0, 0, LIFT * k / 3], **ori, **hk, seeds=6, up_tol=0.35,
                                       axis_perp=axis, seed_x=xs, pos_tol=0.006)
            if xk is None:
                break
            xs = list(xk.values())
            up_seq.append(xs)
        node.traj(arm, names, up_seq, 0.7)
        wait(1.0)
        snap("3_levantada", g + [0, 0, LIFT], rep)
        rise = truth(obj)[2, 3] - z0
        m["subida_mm"] = 1000 * rise
        m["agarre_fisico"] = bool(rise >= 0.7 * LIFT) and not m["pegado"]
        m["levantado"] = bool(rise >= 0.7 * LIFT)
        if theta is not None:
            # sostener: el objeto sigue arriba después de `sostener` s (un agarre que resbala lo deja caer)
            wait(a.sostener)
            m["subida_sostenida_mm"] = 1000 * (truth(obj)[2, 3] - z0)
            m["sostenido"] = bool(m["subida_sostenida_mm"] >= 700 * LIFT)
        # 7. dejarlo y volver
        node.traj(arm, names, [x for x in up_seq[::-1][1:]] + [seq[-1]], 0.7)
        if m["pegado"]:
            detach(obj)
        node.move(hand, q_pre, 1.0)
        node.traj(arm, names, [list(x_p.values())], 1.5)
        node.move(hand, q_pre, 0.8)
        # vuelta: la trayectoria de MoveIt del reposo al preagarre, al revés (sin choques por construcción: antes,
        # planificar de nuevo fallaba a menudo y el respaldo directo dejaba la mano apoyada en la mesa)
        log.append(("retirada_inversa", run_reversed(node, arm, ida)))
        node.move(hand, G.joints("abierta", side), 0.8)
        if any(abs(node.joints()[n] - v) > 0.1 for n, v in rest[group].items()):
            log.append(("retirada_moveit", safe_rest(node, group, rest[group], IK[side], surf['top'], PL['E'])))
        m["log"] = log
        rows.append(m)
        print(f"rep {rep} {side} {a.objeto}: detección {m['det_err_xy_mm']:.1f} mm, TCP–objeto {m['tcp_err_xy_mm']:.1f} mm"
              f" (z {m['tcp_err_z_mm']:+.1f}, inclinado {m['inclinacion_deg']:.0f}°), empuje al bajar {m['empuje_bajar_mm']:.1f} mm, tras cerrar {m['obj_desplazado_mm']:.1f} mm, subida "
              f"{m['subida_mm']:.0f} mm → criterio {m['criterio_ok']}, físico {m['agarre_fisico']}, pegado {m['pegado']}, "
              f"levantado {m['levantado']}" + (f", sostenido {m['sostenido']} [{theta['origen']} {theta['pre']}/{theta['post']}"
                                            f" a {theta['a']:.2f}]" if theta is not None else ""))
    node.tgt.publish(String(data=""))
    for h in cams.values():
        sim.removeObjects([h])
    ok = [r for r in rows if "fallo" not in r]
    summ = {"reps": len(rows), "ejecutados": len(ok), "fallos": [r["fallo"] for r in rows if "fallo" in r],
            "agarre_fisico": sum(r["agarre_fisico"] for r in ok), "pegado": sum(r["pegado"] for r in ok),
            "levantado": sum(r["levantado"] for r in ok),
            "criterio_lat_ok": sum(r["tcp_err_xy_mm"] <= 1000 * LAT_OK for r in ok),
            "sostenido": sum(bool(r.get("sostenido")) for r in ok)}
    print(summ)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        json.dump({"resumen": summ, "reps": rows}, open(os.path.join(a.out, "report.json"), "w"), indent=1,
                  default=float)
    exe.shutdown()
    th.join(timeout=2)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
