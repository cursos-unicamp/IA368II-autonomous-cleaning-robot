"""SAM trae un objeto en la casa: navega al mueble, lo coge con la manipulación de Ervin y lo entrega.

    sam_coppelia/scripts/sam_fetch --ros-args -p port:=23000      # entorno ~/.venvs/sam_manip (ZMQ, sklearn)
    ros2 topic pub -w 1 --once /pepper/fetch std_msgs/String "data: banana"
    ros2 topic pub -w 1 --once /pepper/fetch std_msgs/String \
        'data: {"object": "banana", "place": "mesa_cocina", "deliver": {"person": [3.0, -0.5]}}'
    ros2 topic pub -w 1 --once /pepper/fetch std_msgs/String 'data: {"object": "botella", "deliver": {"bin": "cocina"}}'

Mismo protocolo que `fetch_object` de Pepper en Gazebo (pepper_fetch, rama main), así el bridge de la app y Gemini
(`bring_object`) no cambian: /pepper/fetch (texto con el objeto, o JSON {object, place?, deliver?}; "gracias",
"dámela"... mientras ofrece = la persona lo toma; "soltar" = abrir la mano) y /pepper/fetch_status (JSON con
`phase` = going | looking | approaching | reaching | grasping | holding | delivering | offering | delivered |
released | dropped | not_found | unreachable | nav_failed | busy | error, `text` y datos). Lo que dice SAM, en
/pepper/say.

Cadena (un solo dueño del robot mientras dura: el cleaner se pausa con /pepper/fetch y /pepper/fetch_status):
  1. going: si está en la base de carga, sale (/pepper/dock_cmd undock). Nav2 (NavigateToPose) a una pose en la
     recta de entrada al mueble, `pre_distances` detrás de la pose de agarre de Ervin
     (build_house_manip.place_frame: base_footprint de Ervin a E del borde, mirando al mueble).
  2. approaching: aproximación fina en lazo cerrado (fine_approach.py, /sam/cmd_vel + /sam/odom_groundtruth) hasta
     `tol_xy`/`tol_yaw` de esa pose (el agarre aprendido depende de ella).
  3. looking: base estática (`freeze_base`, como en los bancos de Ervin), la mesa en la escena de MoveIt, detector
     encendido (/sam/detector_enable) y `perceive` de sam_skills (pose del objeto con la cámara RGB-D de la cabeza).
  4. reaching/grasping: hasta `grasp_attempts` intentos como el árbol clean_table de Ervin: brazo colgando →
     volver a percibir → pose base → `pickup` (GMM de demostraciones, espejado para la mano izquierda).
  5. holding: subir la mano, recogerla junto al cuerpo (pose de transporte de Ervin), quitar la mesa de MoveIt,
     apagar el detector, cabeza al frente, base dinámica y retroceder por la recta (fine_approach, sin Nav2).
     Con `carry.attach` el objeto se pega a la palma sólo durante el transporte (respaldo: con agarre físico puede
     caerse al conducir; se vigila y se avisa con `dropped`).
  6. delivering/offering: Nav2 a `handover.distance` de la persona (varios ángulos, como Pepper), de frente, brazo
     estirado (`offer_at`), "Aquí tienes…", espera "gracias" o `offer_wait` s; abre la mano. La persona simulada
     no puede tomarlo: cae al piso y, con `restock`, vuelve a su sitio del mueble para el siguiente pedido.
     Con deliver {"bin": cuarto}: Nav2 + aproximación fina a la pose de soltar del basurero de ese cuarto
     (config/house.yaml `bins`), suelta con la postura de Ervin (torso −0,3, mano sobre el centro) y comprueba que
     cayó adentro. Sin teletransporte de la base (el drop_in_bin de Ervin la movía con setObjectMatrix).

Tiempos: sam_skills espera con time.sleep (reloj de pared); la casa va a ~0,45× del tiempo real, así que su `time`
se cambia por uno de tiempo de simulación (SimClock, reloj ROS de este nodo con use_sim_time).
"""
import json
import math
import os
import sys
import threading
import time
import traceback

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, String

from . import fine_approach as FA
from . import fetch_tree as FT
from . import intents
from . import pt as PT

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))           # (symlink-install: el módulo instalado apunta aquí)
MANIP = os.environ.get("SAM_MANIP_DIR", os.path.join(REPO, "sam_manipulacion"))
sys.path.insert(0, os.path.join(MANIP, "tools"))

HEAD = "/pepper/Head_controller/follow_joint_trajectory"   # puente de Ervin (la escena cede la cabeza: build_scene)
RELEASE_WORDS = ("soltar", "suelta", "sueltala", "sueltalo", "deja", "dejala", "dejalo", "release", "drop", "solte",
                 "larga")
TAKE_WORDS = RELEASE_WORDS + ("gracias", "dame", "damela", "damelo", "toma", "tomo", "cojo", "agarro", "recibo",
                              "la tomo", "lo tomo",
                              # português (2026-12-02)
                              "obrigado", "obrigada", "solta", "solte", "pode soltar", "pego", "peguei", "me da",
                              "valeu", "recebi")
ACTIVE = ("going", "looking", "approaching", "reaching", "grasping", "holding", "delivering", "offering")


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


class SimClock:
    """Sustituto del módulo `time` para sam_skills: sleep/time en tiempo de simulación (reloj ROS del nodo)."""

    def __init__(self, node):
        self.node = node

    def time(self):
        if not self.node.have_clock:
            return time.time()
        return self.node.get_clock().now().nanoseconds * 1e-9

    def sleep(self, dt):
        if not self.node.have_clock:
            return time.sleep(dt)
        end = self.time() + dt
        wall_end = time.time() + 20 * dt + 5.0          # simulación detenida: no colgarse para siempre
        while self.time() < end and time.time() < wall_end and rclpy.ok():
            time.sleep(0.01)

    def __getattr__(self, name):
        return getattr(time, name)


def make_house_sam(SK, node_clock, port, out_dir, photos=False):
    """sam_skills.Sam adaptado a la casa (clase creada aquí porque sam_skills se importa en tiempo de ejecución)."""
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.action import MoveGroup

    A, kin, BH, CC, PC = SK.A, SK.kin, SK.BH, SK.CC, SK.PC
    PKG = SK.PKG

    class HouseSam(SK.Sam):
        """Lo mismo que Sam (acciones del árbol de Ervin), salvo:
        - no hace rclpy.init (ya lo hizo este proceso) ni busca la superficie en la escena al crearse;
        - `relocate(lugar)` cambia de lugar (postura base, ruta enseñada y la mesa en MoveIt, calculada con PLACES);
        - los objetos pueden tener otro nombre en la escena (`alias`: dos bananas no pueden llamarse igual);
        - `goto` no comprueba nada: la navegación la hace FetchNode."""

        def __init__(self):    # noqa: D401  (no llama a Sam.__init__)
            self.place, self.PL, self.low = None, None, False
            self.out_dir = out_dir
            os.makedirs(out_dir, exist_ok=True)
            self.photos = photos
            self.rng = np.random.default_rng(0)
            ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
            self.rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
            urdf = kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf"))
            self.G = A.Grasp(PKG, urdf)
            self.IK = {s: A.ArmIK(urdf, s) for s in "RL"}
            self.names = {s: A.arm_joints(s) for s in "RL"}
            self.sim = RemoteAPIClient(port=port).require("sim")
            self.sam = self.sim.getObject(ex["robot"])
            self.T_sbf = np.array(ex["T_sam_base_footprint"])
            self.motors = {n: self.sim.getObject(f"/Sam/{n}", {"noError": True}) for n in ("rightMotor", "leftMotor")}
            self.ex = ex
            self.node = PC.Pick()
            self.node.mg = ActionClient(self.node, MoveGroup, "move_action")
            self.det = None
            self.node.create_subscription(String, "/sam/objetos", self._det_cb, 5)
            self.head = ActionClient(self.node, FollowJointTrajectory, HEAD)
            self.use_detector = True
            self.lean, self.knee = -0.15, 0.0
            self.pose_base, self.route = None, []
            self.hand = {s: {"pre": "preforma_pinza", "post": "pinza", "cierre": 0.0, "obj": "banana"} for s in "RL"}
            self.active = None
            self.z_rest = {}
            self.trial = 0
            self.alias = {}
            self.handles = {}
            self.log = open(os.path.join(out_dir, "acciones.jsonl"), "a")

        # ------------------------------------------------------------ lugar
        def relocate(self, place, alias=None):
            self.place, self.PL = place, BH.PLACES[place]
            self.low = self.PL.get("modo") == "abajo"
            self.alias = dict(alias or {})
            self.lean, self.knee = (self.PL["posturas"][1] if self.low else (-0.15, 0.0))
            f_pb = os.path.join(PKG, "config", f"pose_base_{place}.json")
            self.pose_base = json.load(open(f_pb)) if os.path.exists(f_pb) else None
            if self.pose_base:
                self.lean, self.knee = self.pose_base["HipPitch"], self.pose_base["KneePitch"]
            f_rt = os.path.join(PKG, "config", f"ruta_inicial_{place}.json")
            self.route = json.load(open(f_rt))["puntos"] if os.path.exists(f_rt) else []
            self.z_rest = {}
            self.handles = {k: h for k, h in self.handles.items() if self.sim.isHandle(h)
                            and self.sim.getObjectParent(h) == -1}      # sólo los que siguen en la raíz

        def surface_bf(self):
            """la superficie del lugar (PLACES: x, y, top, grosor) en base_footprint, para la escena de MoveIt"""
            PL = self.PL
            Tw = self.T_w_bf()
            c_w = np.array([(PL["x"][0] + PL["x"][1]) / 2, (PL["y"][0] + PL["y"][1]) / 2, PL["top"] / 2, 1.0])
            c = (kin.inv(Tw) @ c_w)[:3]
            return {"name": "superficie", "center": c, "yaw": -yaw_of(Tw),
                    "size": np.array([PL["x"][1] - PL["x"][0], PL["y"][1] - PL["y"][0], PL["top"]]),
                    "top": float(PL["top"] - Tw[2, 3]), "grosor": PL.get("grosor")}

        def add_surface(self):
            CC.add_table(self.node, self.surface_bf())

        def remove_surface(self):
            from moveit_msgs.msg import CollisionObject, PlanningScene
            from moveit_msgs.srv import ApplyPlanningScene
            ps = PlanningScene(is_diff=True)
            ps.world.collision_objects = [CollisionObject(id="superficie", operation=CollisionObject.REMOVE)]
            cli = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")
            if cli.wait_for_service(timeout_sec=5):
                f = cli.call_async(ApplyPlanningScene.Request(scene=ps))
                t0 = time.time()
                while not f.done() and time.time() < t0 + 5:
                    time.sleep(0.01)

        # ------------------------------------------------------------ objetos con alias
        def handle(self, name):
            """handle del objeto, guardado la primera vez: "/banana" sólo encuentra el de la RAÍZ de la escena; pegado a
            la palma (carry.attach) deja de estarlo y "/banana" pasaba a dar la banana decorativa de la barra de la
            cocina (/house/kitchen) → «se me cayó» falso (2026-11-28)"""
            key = self.alias.get(name, name)
            h = self.handles.get(key)
            if h is not None and self.sim.isHandle(h):
                return h
            # puede haber varios con el mismo nombre (la casa trae una banana decorativa en la barra): el más cercano
            # al mueble del lugar actual
            cands = []
            for i in range(8):
                hi = self.sim.getObject(f"/{key}", {"index": i, "noError": True})
                if hi == -1:
                    break
                cands.append(hi)
            if not cands:
                return -1
            if len(cands) > 1 and self.PL is not None:
                cx, cy = (self.PL["x"][0] + self.PL["x"][1]) / 2, (self.PL["y"][0] + self.PL["y"][1]) / 2
                cands.sort(key=lambda hi: math.hypot(*(np.array(self.sim.getObjectPosition(hi, self.sim.handle_world)[:2])
                                                        - [cx, cy])))
            self.handles[key] = cands[0]
            return cands[0]

        def T_obj(self, name):
            h = self.handle(name)
            Tb = kin.inv(self.T_w_bf()) @ np.vstack([np.array(self.sim.getObjectMatrix(h, self.sim.handle_world))
                                                     .reshape(3, 4), [0, 0, 0, 1]])
            Tb[:3, 3] = Tb[:3, 3] + Tb[:3, :3] @ np.array(BH.OBJECTS[name].get("agarre_local", [0, 0, 0]))
            return Tb

        def perceive_truth(self):
            found = []
            for (name, place) in SK.MODELS:
                if place != self.place or self.handle(name) == -1:
                    continue
                T = self.T_obj(name)
                on_surface = abs(T[2, 3] - (self.PL["top"] + BH.OBJECTS[name]["size"][2] / 2)) < 0.05
                in_reach = self.PL["E"] < T[0, 3] < self.PL["E"] + 0.30 and abs(T[1, 3]) < 0.35
                if on_surface and in_reach:
                    found.append({"name": name, "side": "R" if T[1, 3] < 0 else "L", "T": T.tolist(),
                                  "xy": [round(float(T[0, 3]), 3), round(float(T[1, 3]), 3)]})
            self._log("perceive", detector=False, objects=[{k: v for k, v in f.items() if k != "T"} for f in found])
            return found

        def goto(self, place):
            return True

        # ------------------------------------------------------------ casa
        def axle_offset(self):
            """punto medio del eje de las ruedas (base_footprint de sam_ros2.lua) en el base_footprint de Ervin"""
            Tw = self.T_w_bf()
            ps = [np.r_[self.sim.getObjectPosition(h, self.sim.handle_world), 1.0] for h in self.motors.values()
                  if h != -1]
            if len(ps) != 2:
                return np.array([0.063, 0.0])             # GIRO["pivote"] de Ervin
            m = (kin.inv(Tw) @ ((ps[0] + ps[1]) / 2))[:2]
            return m

        def set_static(self, static):
            sim = self.sim
            if getattr(self, "_static", None) == bool(static):
                return
            sim.setObjectInt32Param(self.sam, sim.shapeintparam_static, 1 if static else 0)
            sim.resetDynamicObject(self.sam)
            self._static = bool(static)

        def attach(self, name, s):
            """respaldo del transporte: hijo estático de la palma, sin colisión (como pick_check de Ervin)"""
            sim = self.sim
            palm = sim.getObject(self.ex["manos"]["Left" if s == "L" else "Right"]["links"][f"{s.lower()}_ah_palm"]
                                 ["body"]["coppelia"])
            h = self.handle(name)
            sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
            sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
            sim.setObjectParent(h, palm, True)
            sim.resetDynamicObject(h)

        def detach(self, name):
            sim = self.sim
            h = self.handle(name)
            sim.setObjectParent(h, -1, True)
            sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
            sim.setObjectInt32Param(h, sim.shapeintparam_static, 0)
            sim.resetDynamicObject(h)

        def world_matrix(self, name):
            return list(self.sim.getObjectMatrix(self.handle(name), self.sim.handle_world))

        def restock(self, name, M):
            sim = self.sim
            h = self.handle(name)
            if sim.getProperty(h, "dynamicFlag") == 0:      # perdió la dinámica al caer (hallazgo de Ervin)
                new = sim.copyPasteObjects([h], 0)[0]
                sim.removeObjects([h])
                sim.setObjectAlias(new, self.alias.get(name, name))
                h = new
                self.handles[self.alias.get(name, name)] = h
            sim.setObjectParent(h, -1, True)
            sim.setObjectInt32Param(h, sim.shapeintparam_static, 0)
            sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
            sim.setObjectMatrix(h, sim.handle_world, M)
            sim.resetDynamicObject(h)

        def obj_world_z(self, name):
            return float(self.sim.getObjectPosition(self.handle(name), self.sim.handle_world)[2])

        def palm_dist(self, name, s):
            """distancia (m) del objeto a la palma de la mano `s`: si se aleja, se cayó"""
            p = np.array(self.sim.getObjectPosition(self.handle(name), self.sim.handle_world))
            Tw = self.T_w_bf()
            pa, _ = self.pose_now(s)
            return float(np.linalg.norm(p - (Tw @ np.r_[pa, 1.0])[:3]))

        def carry(self, s):
            """subir la mano, torso derecho y mano junto al cuerpo (como el comienzo de drop_in_bin de Ervin)"""
            self.raise_hand(s)
            self.lean, self.knee = 0.0, 0.0
            self.pelvis()
            time.sleep(1.0)
            q = {**self.node.joints(), "HipPitch": 0.0, "KneePitch": 0.0}
            xc = self._carry_pose(s, q)
            if xc is None:
                return False
            self.node.traj(self.ctrl(s)[0], self.names[s], [xc], 1.5)
            time.sleep(0.5)
            return True

        def offer(self, s, at):
            """brazo estirado hacia la persona (TCP en `at`, base_footprint; y con el signo de la mano)"""
            sg = -1 if s == "R" else 1
            q = {**self.node.joints(), "HipPitch": 0.0, "KneePitch": 0.0}
            seed = self.arm_state(s)[1]
            for dx, dz in ((0, 0), (-0.04, 0), (-0.04, -0.06), (-0.08, -0.04), (0.03, -0.08)):
                x, _ = self._ik_sym(s, q, np.array([at[0] + dx, sg * at[1], at[2] + dz]), seed)
                if x is not None:
                    self.node.traj(self.ctrl(s)[0], self.names[s], [x], 2.0)
                    time.sleep(0.5)
                    self.trial += 1
                    self.snap(f"{self.trial:02d}_entrega", self.pose_now(s)[0])
                    return True
            return False

        def open_hand(self, s):
            self.hand[s]["cierre"] = 0.0
            self.send_hand(s, 0.6, wait=True)

        def release_over_bin(self, name, s, hb, BIN, detach=False):
            """soltar sobre el basurero con la postura de Ervin (torso −0,3, mano sobre el centro) y comprobar.
            detach: el objeto va pegado a la palma (carry.attach); se despega con la mano YA abierta sobre la boca. Si se
            despegaba antes (mano cerrada, brazo en transporte) el objeto volvía a chocar dentro de los dedos cerrados y a
            veces se quedaba trabado en el pulgar y caía fuera al bajar el brazo (banana 3/5 fuera, 2026-11-29)."""
            sim = self.sim
            self.lean = BH.GIRO["torso"]
            self.pelvis()
            time.sleep(1.0)
            cb = (kin.inv(self.T_w_bf()) @ np.r_[sim.getObjectPosition(hb, sim.handle_world), 1])[:3]
            q = {**self.node.joints(), "HipPitch": self.lean}
            xc = self.arm_state(s)[1]
            # objetos planos (banana, 0.18 m de largo; boca interior 0.22 m, borde a 0.55 m): soltar más bajo. A 0.72 m caía
            # 17 cm, giraba y a veces rebotaba en el borde (2/3 fuera, 2026-11-29); antes la bajada sólo se aplicaba al
            # primer punto, que nunca es alcanzable
            dz = float(getattr(self, "flat_drop_dz", -0.06)) if BH.OBJECTS[name]["size"][2] < 0.08 else 0.0
            # Ervin suelta en (centro + 5 cm hacia el fondo); con la base a 2–3 cm de su pose (no se teletransporta)
            # ese punto queda fuera de alcance: se prueban puntos dentro de la boca (lado interior 22 cm), primero
            # el de Ervin y después más cerca del robot
            sg = 1.0 if cb[1] >= 0 else -1.0
            x, used = None, None
            for ddx, ddy in ((0.05, 0.0), (0.0, 0.0), (-0.03, 0.0), (0.0, -0.03), (-0.03, -0.03), (-0.05, -0.03),
                             (-0.05, -0.05)):
                p_ = np.array([cb[0] + ddx, cb[1] + sg * ddy, BH.GIRO["suelta"][2] + dz])
                x, _ = self._ik_sym(s, q, p_, xc)
                if x is not None:
                    used = [round(float(v), 3) for v in p_]
                    break
            self.release_point = used
            inside = None
            if x is not None:
                self.node.traj(self.ctrl(s)[0], self.names[s], [x], 1.5)
                time.sleep(0.6)
            self.open_hand(s)            # sin alcance también suelta (al lado del basurero) y se registra
            if detach:
                self.detach(name)
            time.sleep(1.5)
            self.trial += 1
            self.snap(f"{self.trial:02d}_basurero", cb + [0, 0, 0.05], top=True)
            Tb = kin.inv(self.T_w_bf()) @ np.vstack([np.array(sim.getObjectMatrix(hb, sim.handle_world))
                                                     .reshape(3, 4), [0, 0, 0, 1]])
            ob = kin.inv(Tb) @ np.r_[self.T_obj(name)[:3, 3], 1]
            half = BIN["lado"] / 2 - BIN["pared"]
            inside = bool(abs(ob[0]) < half and abs(ob[1]) < half and ob[2] < BIN["alto"] / 2)
            self.node.traj(self.ctrl(s)[0], self.names[s], [xc], 1.5)
            self.lean = 0.0
            self.pelvis()
            return inside

    return HouseSam()


class FetchNode(Node):
    def __init__(self):
        super().__init__("sam_fetch", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        p = self.declare_parameter
        share = os.path.join(REPO, "sam_coppelia", "config")
        self.port = int(p("port", 23000).value)
        self.cfg = yaml.safe_load(open(p("config", os.path.join(share, "fetch.yaml")).value))
        self.house = yaml.safe_load(open(p("house", os.path.join(share, "house.yaml")).value)) or {}
        self.out_dir = p("out_dir", os.path.join(REPO, "results", "coppelia", "fetch")).value
        self.log_file = p("log_file", "").value
        self.photos = bool(p("photos", False).value)
        self.map_frame = p("map_frame", "map").value
        self.groot = None             # publicador Groot2 (Monitor → localhost:groot_port); 0 lo apaga
        gport = int(p("groot_port", 1670).value)
        if gport:
            try:
                from .groot2_pub import Groot2Publisher
                self.groot = Groot2Publisher(gport, logger=self.get_logger())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"Groot2 no disponible en el puerto {gport}: {e!r}")
        ap = self.cfg.get("approach", {})
        self.ap = FA.Params(tol_xy=ap.get("tol_xy", 0.02), tol_yaw=math.radians(ap.get("tol_yaw_deg", 3.0)),
                            v_max=ap.get("v_max", 0.10), retries=ap.get("retries", 3),
                            timeout=ap.get("timeout", 120.0), rot_center=tuple(ap.get("rot_center", (0.0, 0.0))))
        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_status = self.create_publisher(String, "/pepper/fetch_status", 10)
        self.pub_say = self.create_publisher(String, "/pepper/say", 10)
        self.pub_cmd = self.create_publisher(Twist, "/sam/cmd_vel", 10)
        self.pub_det = self.create_publisher(Bool, "/sam/detector_enable", latched)
        self.pub_yaw = self.create_publisher(Float32, "/pepper/head/yaw", 10)
        self.pub_pitch = self.create_publisher(Float32, "/pepper/head/pitch", 10)
        self.pub_speed = self.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.pub_dock = self.create_publisher(String, "/pepper/dock_cmd", 10)
        self.create_subscription(String, "/pepper/fetch", self._fetch_cb, 10, callback_group=cb)
        self.create_subscription(Odometry, "/sam/odom_groundtruth", self._gt_cb, qos_profile_sensor_data,
                                 callback_group=cb)
        self.create_subscription(String, "/pepper/dock_status", self._dock_cb, 10, callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=cb)
        self.amcl = None
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, 10, callback_group=cb)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.gt_msg = None
        self.gt = None
        self.dock_state = "IDLE"
        self.busy = False
        self.offering = None
        self.held = None              # {"name", "side", "place", "home": matriz en el mundo, "attached"}
        self.binned = []              # [(lugar, objeto, matriz)] botados al despejar un mueble (para reponerlos)
        self.have_clock = False
        self.create_subscription(__import__("rosgraph_msgs.msg", fromlist=["Clock"]).Clock, "/clock",
                                 self._clock_cb, qos_profile_sensor_data, callback_group=cb)
        self.sam = None               # HouseSam: se crea en main() (necesita este nodo y el executor)
        self.pub_det.publish(Bool(data=False))
        self.get_logger().info("sam_fetch listo: /pepper/fetch (objetos: " +
                               ", ".join(self.cfg["objects"]) + "; lugares: " + ", ".join(self.cfg["places"]) + ")")

    # ---------------------------------------------------------------- utilidades
    def _clock_cb(self, m):
        self.have_clock = True

    def _gt_cb(self, m):
        self.gt_msg = m
        q = m.pose.pose.orientation
        self.gt = (m.pose.pose.position.x, m.pose.pose.position.y,
                   math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _amcl_cb(self, m):
        self.amcl = (m.pose.pose.position.x, m.pose.pose.position.y)

    def relocalize(self, log, key, max_err=None):
        """Red de seguridad: si tras manipular AMCL quedó a más de `max_err` (fetch.yaml relocalize_max_err) de la pose
        real, se le vuelve a dar la pose real (/initialpose); queda en el registro. La causa de las pérdidas de 0.7–1.5 m
        era física (la base contra la pata de la mesa y el brazo contra el tablero: las ruedas giraban sin que el robot
        girara y la odometría arrastraba a AMCL); con el carril `via` AMCL queda a 0.10–0.20 m y esto no se dispara."""
        if max_err is None:
            max_err = float(self.cfg.get("relocalize_max_err", 0.30))
        if self.gt_msg is None or self.amcl is None:
            return
        g = self.gt_msg.pose.pose.position
        err = math.hypot(self.amcl[0] - g.x, self.amcl[1] - g.y)
        log[f"{key}_amcl_err_m"] = round(err, 3)
        if err <= max_err:
            return
        p = PoseWithCovarianceStamped()
        p.header.frame_id = self.map_frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.pose = self.gt_msg.pose.pose
        p.pose.covariance[0] = p.pose.covariance[7] = 0.01
        p.pose.covariance[35] = 0.01
        for _ in range(3):
            self.pub_init.publish(p)
            self.wait(0.3)
        log[f"{key}_relocalized"] = True
        self.get_logger().warn(f"AMCL a {err:.2f} m de la pose real tras {key}: recolocado con /initialpose")
        self.wait(1.0)

    def _dock_cb(self, m):
        try:
            self.dock_state = json.loads(m.data).get("state", "IDLE")
        except ValueError:
            pass

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, sec):
        SimClock(self).sleep(sec)

    def say(self, text):
        self.get_logger().info(f"SAM: {text}")
        self.pub_say.publish(String(data=text))

    def status(self, phase, text="", **extra):
        self.get_logger().info(f"[{phase}] {text}")
        self.pub_status.publish(String(data=json.dumps({"phase": phase, "text": text, **extra}, ensure_ascii=False)))

    def cmd(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)

    def head(self, yaw=0.0, pitch=0.0):
        self.pub_yaw.publish(Float32(data=float(yaw)))
        self.pub_pitch.publish(Float32(data=float(pitch)))

    def speed(self, percent):
        self.pub_speed.publish(SpeedLimit(percentage=True, speed_limit=float(percent)))

    def detector(self, on):
        self.pub_det.publish(Bool(data=bool(on)))

    # ---------------------------------------------------------------- pedidos
    def _fetch_cb(self, msg):
        offering = self.offering
        words = intents.norm(msg.data.replace('"', " "))
        if offering is not None and any(f" {w} " in words for w in TAKE_WORDS):
            offering.set()
            return
        if self.busy:
            self.status("busy", "Estou ocupado com outro pedido.")
            return
        if self.sam is None:
            self.status("error", "Ainda estou me conectando ao simulador.")
            return
        self.busy = True
        threading.Thread(target=self._handle, args=(msg.data,), daemon=True).start()

    def _handle(self, text):
        log = {"text": text, "t": self.now()}
        if self.sam is not None:       # fotos de cada pedido en su carpeta (sam_skills.snap numera desde 01)
            self.sam.out_dir = os.path.join(self.out_dir, time.strftime("pedido_%Y%m%d_%H%M%S"))
            os.makedirs(self.sam.out_dir, exist_ok=True)
            log["fotos"] = self.sam.out_dir
        try:
            req = None
            try:
                req = json.loads(text)
            except ValueError:
                pass
            if not isinstance(req, dict):
                req = {"object": text}
            otext = str(req.get("object", ""))
            words = intents.norm(otext)
            if req.get("clear"):                    # "limpia la mesa" / "limpia el sofá": todo lo de encima, a la basura
                self.clear_surface(str(req["clear"]), req.get("deliver") or {}, log)
                return
            if intents.parse(otext) == {"kind": "restock"} or req.get("restock"):
                self.restock_all(log)
                return
            if any(f" {w} " in words for w in RELEASE_WORDS) and not intents.object_of(otext):
                self.release(log)
                return
            obj = req.get("object") if req.get("object") in self.cfg["objects"] else intents.object_of(otext)
            place = req.get("place") if req.get("place") in self.cfg["places"] else \
                intents.place_of(otext + " " + str(req.get("place") or ""), self.cfg["places"])
            deliver = req.get("deliver")
            if deliver == "here":
                deliver = {"pose": list(self.gt)} if self.gt else None
            log.update(object=obj, place=place, deliver=deliver)
            if obj is None:
                self.abort(log, "Por enquanto só consigo trazer a banana ou a garrafa.", "not_found")
                return
            if place is None and req.get("place"):
                self.abort(log, f"Não sei pegar coisas em {req['place']}.", "unreachable")
                return
            if place is None:
                place = self.cfg["objects"][obj]["default_place"]
            if (obj, place) not in self.SK.MODELS:
                pn = self.cfg["places"][place]["name"]
                self.abort(log, f"Não sei pegar {self.cfg['objects'][obj]['name']} {PT.em(pn)}.", "unreachable")
                return
            # árbol de comportamiento del pedido (fetch_tree.py), en vivo en Groot2 (puerto `groot_port`)
            c = {"obj": obj, "place": place, "log": log, "announce": not deliver,
                 "n": int(self.cfg.get("grasp_attempts", 3))}
            FT.run_tree(FT.build(self, c, deliver), c, groot=self.groot)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Error: {e!r}\n{traceback.format_exc()}")
            log["error"] = repr(e)
            self.status("error", f"Error: {e}")
            self.say("Desculpe, algo deu errado.")
        finally:
            self.cleanup()
            log["duration_s"] = round(self.now() - log["t"], 1)
            if self.log_file:
                os.makedirs(os.path.dirname(self.log_file) or ".", exist_ok=True)
                with open(self.log_file, "a") as f:
                    f.write(json.dumps(log, ensure_ascii=False, default=str) + "\n")
            self.busy = False

    def abort(self, log, text, phase):
        self.status(phase, text)
        self.say(text)
        log["result"] = phase

    def cleanup(self):
        """deja el robot como lo encontró: detector apagado, cabeza al frente, sin límite de velocidad, base
        dinámica, sin la mesa en MoveIt"""
        self.detector(False)
        self.head(0.0, 0.0)
        self.speed(0.0)
        self.cmd(0.0, 0.0)
        S = self.sam
        if S is not None:
            for fn in (lambda: S.set_static(False), S.remove_surface):
                try:
                    fn()
                except Exception as e:  # noqa: BLE001
                    self.get_logger().warn(f"cleanup: {e!r}")

    # ---------------------------------------------------------------- navegación
    def undock(self):
        if self.dock_state in ("IDLE", "FAILED"):
            return True
        self.say("Saio da base de carga.")
        self.pub_dock.publish(String(data="undock" if self.dock_state == "CHARGING" else "cancel"))
        t0 = self.now()
        while self.dock_state not in ("IDLE", "FAILED") and self.now() < t0 + 60.0:
            self.wait(0.5)
        return self.dock_state in ("IDLE", "FAILED")

    def navigate(self, x, y, yaw, timeout=240.0, watch=None, stuck_within=None, stuck_s=15.0):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("navigate_to_pose no responde")
            return False
        g = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        g.pose = ps
        for attempt in range(3):          # "another navigator is processing": el cleaner aún cancela su meta
            f = self.nav.send_goal_async(g)
            t0 = time.time()
            while not f.done() and time.time() < t0 + 10:
                time.sleep(0.02)
            h = f.result() if f.done() else None
            if h is not None and h.accepted:
                break
            self.wait(1.0)
        else:
            return False
        r = h.get_result_async()
        t0, tw = self.now(), self.now()
        ts, ps = self.now(), self.gt
        while not r.done():
            if self.now() > t0 + timeout:
                h.cancel_goal_async()
                return False
            # trabado al lado de la meta (MPPI sin avance y recuperaciones que no salen): cancelar y que siga la
            # aproximación fina en vez de esperar todas las recuperaciones de Nav2
            if stuck_within is not None and self.gt is not None and ps is not None:
                if math.hypot(self.gt[0] - ps[0], self.gt[1] - ps[1]) > 0.03:
                    ts, ps = self.now(), self.gt
                elif self.now() > ts + stuck_s and math.hypot(self.gt[0] - x, self.gt[1] - y) < stuck_within:
                    self.get_logger().warn(f"Nav2 sin avanzar {stuck_s:.0f} s a "
                                           f"{math.hypot(self.gt[0] - x, self.gt[1] - y):.2f} m de la meta: cancelo")
                    h.cancel_goal_async()
                    return False
            if watch is not None and self.now() > tw + 2.0:
                tw = self.now()
                if not watch():
                    h.cancel_goal_async()
                    return False
            time.sleep(0.05)
        return r.result().status == GoalStatus.STATUS_SUCCEEDED

    def axle_goal(self, T_goal_e):
        """pose de agarre de Ervin (base_footprint de Ervin, 4×4 en el mundo) → (x, y, yaw) del eje de las ruedas"""
        off = self.sam.axle_offset()
        p = T_goal_e @ np.array([off[0], off[1], 0.0, 1.0])
        return float(p[0]), float(p[1]), yaw_of(T_goal_e)

    def staged(self, staging, goal, log, key, watch=None, via=()):
        """Nav2 a `staging` [x, y, yaw°] (espacio abierto; tolerancia de Nav2 0.25 m) y desde ahí recto hasta
        `goal` (eje de las ruedas) con el ground truth, giro final y correcciones (fine_approach.point_turn). Ir
        directo con Nav2 a la pose de agarre no sirve: se mete entre el mueble y la pared y no sale (subagente B)."""
        sx, sy, syaw = float(staging[0]), float(staging[1]), math.radians(float(staging[2]))
        ok = False
        # ya al lado del staging: Nav2 no tiene sitio para maniobrar; se entra directo con la aproximación fina
        d0 = math.hypot(self.gt[0] - sx, self.gt[1] - sy) if self.gt else 99.0
        skip = d0 < float(self.cfg.get("skip_nav_within", 0.6))
        if skip:
            self.get_logger().info(f"{key}: a {d0:.2f} m del staging, sin Nav2")
            log[f"{key}_sin_nav2"] = round(d0, 3)
            ok = True
        # Nav2 aborta si una persona que camina se cruza (MPPI "fail to compute path"): esperar a que pase y reintentar
        for k in range(0 if skip else int(self.cfg.get("nav_attempts", 4))):
            if self.navigate(sx, sy, syaw, watch=watch, stuck_within=float(self.cfg.get("skip_nav_within", 0.6))):
                ok = True
                break
            if watch is not None and not watch():
                return False
            dn = math.hypot(self.gt[0] - sx, self.gt[1] - sy) if self.gt else 99.0
            if dn < float(self.cfg.get("skip_nav_within", 0.6)):
                # se trabó ya al lado (rincón del basurero de la sala: el sofá, un mueble y la pared a 0.35–0.6 m;
                # MPPI "Failed to make progress", spin "Collision Ahead"): sigue la aproximación fina, sin reintentar
                self.get_logger().warn(f"Nav2 no llegó a {key}, pero estoy a {dn:.2f} m: aproximación fina")
                log[f"{key}_nav2_trabado_m"] = round(dn, 3)
                break
            self.get_logger().warn(f"Nav2 no llegó a {key} (intento {k + 1}): espero y reintento")
            self.wait(3.0)
        d = math.hypot(self.gt[0] - sx, self.gt[1] - sy) if self.gt else 99.0
        log[f"{key}_staging_err_m"] = round(d, 3)
        if not ok and d > 0.6:
            return False
        # puntos de paso con el ground truth antes del tramo final: el recto en diagonal del staging a la mesa del
        # comedor pasaba con el costado de SAM sobre la pata sureste (las ruedas patinaban → la odometría y AMCL
        # se perdían); con `via` entra por un carril que deja la pata a un lado (house.yaml manipulation.approach)
        for vx, vy in via:
            FA.rotate_to(lambda: self.gt, self.cmd, self.now, self.wait,
                         math.atan2(vy - self.gt[1], vx - self.gt[0]), tol=math.radians(2.0))
            FA.drive_to(lambda: self.gt, self.cmd, self.now, self.wait, vx, vy, reverse=False, tol=0.01,
                        v_max=self.ap.v_max)
        r = FA.point_turn(lambda: self.gt, self.cmd, self.now, self.wait, goal, self.ap,
                          log=lambda t: self.get_logger().info(t))
        log[key] = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}
        self.get_logger().info(f"aproximación fina ({key}): {log[key]}")
        return r["ok"] or math.hypot(r["ex"], r["ey"]) < 2 * self.ap.tol_xy

    def back_out(self, staging, log, key, via=()):
        for vx, vy in reversed(list(via)):                           # sale por el mismo carril de entrada
            FA.back_out(lambda: self.gt, self.cmd, self.now, self.wait, (vx, vy))
        d = FA.back_out(lambda: self.gt, self.cmd, self.now, self.wait, (float(staging[0]), float(staging[1])))
        log[key] = round(d, 3)
        return d

    # ---------------------------------------------------------------- recoger (pasos del árbol, fetch_tree.py)
    def f_salir(self, c):
        """going: sale de la base de carga, la escena del mueble y los brazos colgando"""
        S = self.sam
        obj, place, log = c["obj"], c["place"], c["log"]
        pc, oc = self.cfg["places"][place], self.cfg["objects"][obj]
        c["oname"], c["pname"] = oname, pname = oc["name"], pc["name"]
        c["a_place"] = a_place = PT.a(pname)
        self.status("going", f"Vou {a_place} buscar {oname}.", object=obj, place=place)
        if c["announce"]:
            self.say(f"Vou {a_place} buscar {oname}.")
        if not self.undock():
            self.abort(log, "Não consigo sair da base de carga.", "nav_failed")
            return False
        S.relocate(place, pc.get("scene_alias"))
        if S.handle(obj) == -1:
            self.abort(log, f"Não encontro {oname} na cena.", "not_found")
            return False
        c["home_M"] = S.world_matrix(obj)
        S.set_static(False)
        for s in "RL":
            if S.hand[s]["cierre"] > 0:
                S.open_hand(s)
            S.arm_rest(s)
        return True

    def f_acercarse(self, c):
        """approaching: Nav2 al staging y aproximación fina a la pose de agarre de Ervin"""
        S, SK, place, log = self.sam, self.SK, c["place"], c["log"]
        T_goal = SK.BH.place_frame(SK.BH.PLACES[place], 0.0)
        goal = self.axle_goal(T_goal)
        log["grasp_goal"] = [round(v, 3) for v in goal]
        self.status("approaching", f"Me aproximo {PT.de(c['pname'])}.")
        ap_cfg = ((self.house.get("manipulation") or {}).get("approach") or {}).get(place, {})
        staging = ap_cfg.get("staging")
        self.via = [tuple(map(float, v)) for v in ap_cfg.get("via", [])]
        if staging is None:
            staging = list(FA.pose_behind(goal, 0.6)[:2]) + [math.degrees(goal[2])]
        self.staging = staging
        if not self.staged(staging, goal, log, "approach", via=self.via):
            self.abort(log, f"Não consigo chegar {PT.a(c['pname'])}.", "nav_failed")
            return False
        self.cmd(0.0, 0.0)
        self.wait(0.6)
        if self.cfg.get("freeze_base", True):
            S.set_static(True)
        S.add_surface()
        return True

    def f_buscar(self, c):
        """looking: detector encendido y percibir"""
        log = c["log"]
        self.status("looking", f"Procuro {c['oname']}.")
        self.detector(True)
        self.wait(1.0)
        c["target"] = self.find(c["obj"], log)
        c["k"] = 0
        if c["target"] is None:
            self.abort(log, f"Não vejo {c['oname']} {PT.em(c['pname'])}.", "not_found")
            self.sam.set_static(False)
            return False
        return True

    def f_preparar(self, c):
        """reaching (árbol clean_table de Ervin): en los reintentos brazo colgando → volver a percibir; pose base"""
        S, obj, log = self.sam, c["obj"], c["log"]
        if c["target"] is None:              # dejó de verlo en un reintento anterior: no quedan intentos útiles
            return False
        c["k"] += 1
        k, n = c["k"], c["n"]
        s = c["target"]["side"]
        self.status("reaching", f"Tentativa {k} de {n}: estico a mão {'direita' if s == 'R' else 'esquerda'}.",
                    attempt=k, side=s)
        if k > 1:
            if S.hand[s]["cierre"] > 0:
                S.release(s)
            S.home(s, obj)
            S.arm_rest(s)
            c["target"] = self.find(obj, log)
            if c["target"] is None:
                return False
            s = c["target"]["side"]
        S.home(s, obj)
        c["s"] = s
        return True

    def f_agarrar(self, c):
        """grasping: pickup (GMM de demostraciones)"""
        S, obj, s, target = self.sam, c["obj"], c["s"], c["target"]
        self.status("grasping", f"Pego {c['oname']}.", attempt=c["k"])
        held = S.pickup(obj, s, target["T"] if S.use_detector else None)
        c["log"].setdefault("attempts", []).append({"k": c["k"], "side": s, "held": bool(held),
                                                    "err_mm": target.get("err_mm")})
        return bool(held)

    def f_rendirse(self, c):
        """sin agarre tras los intentos: mano abierta, brazo colgando, todo como estaba; falla"""
        S, obj, target = self.sam, c["obj"], c.get("target")
        side = target["side"] if target else "R"
        if S.hand[side]["cierre"] > 0:
            S.release(side)
        S.home(side, obj)
        S.arm_rest(side)
        self.detector(False)
        S.remove_surface()
        S.set_static(False)
        self.abort(c["log"], f"Não consegui pegar {c['oname']}.", "unreachable")
        return False

    def f_salir_con(self, c):
        """holding: pose de transporte y atrás por la recta hasta el staging"""
        S, obj, s, log, oname = self.sam, c["obj"], c["s"], c["log"], c["oname"]
        if not S.carry(s):
            self.get_logger().warn("sin pose de transporte: sigo con la mano arriba")
        attached = bool(self.cfg.get("carry", {}).get("attach", False))
        if attached:
            S.attach(obj, s)
        self.held = {"name": obj, "side": s, "place": c["place"], "home": c["home_M"], "attached": attached,
                     "label": oname}
        log["carry"] = "pegado (respaldo)" if attached else "agarre físico"
        self.detector(False)
        S.remove_surface()
        self.head(0.0, 0.0)
        self.status("holding", f"Peguei {oname}.", carry=log["carry"])
        if not self.held_ok():
            self.dropped(log)
            return False
        # salir: base dinámica y atrás por la recta (Nav2 no planifica bien con la base bajo el tablero)
        S.set_static(False)
        self.wait(0.5)
        self.back_out(self.staging, log, "back_off_m", via=self.via)
        self.relocalize(log, "manipulacion")
        if not self.held_ok():
            self.dropped(log)
            return False
        log["result"] = "holding"
        return True

    def find(self, obj, log):
        """percibir con el detector (como Sam.perceive); con truth_fallback, la pose real si no lo ve"""
        S = self.sam
        S.use_detector = True
        found = [o for o in S.perceive() if o["name"] == obj]
        if not found and self.cfg.get("truth_fallback", False):
            S.use_detector = False
            found = [o for o in S.perceive_truth() if o["name"] == obj]
            log["truth_fallback"] = True
        log.setdefault("perceive", []).append({k: v for k, v in found[0].items() if k != "T"} if found else None)
        return found[0] if found else None

    def held_ok(self):
        h = self.held
        if not h:
            return False
        try:
            return self.sam.palm_dist(h["name"], h["side"]) < 0.15
        except Exception:  # noqa: BLE001
            return True

    def dropped(self, log):
        h, self.held = self.held, None
        lab = h["label"] if h else "o objeto"
        self.abort(log, f"Deixei cair {lab}. Desculpe.", "dropped")
        if h:
            self.sam.open_hand(h["side"])
            self.sam.arm_rest(h["side"])
            if self.cfg.get("handover", {}).get("restock", True):
                self.wait(1.0)
                self.sam.restock(h["name"], h["home"])

    # ---------------------------------------------------------------- entregar
    def d_ir(self, c, dest):
        """delivering: Nav2 hasta la persona (varios ángulos) o hasta la pose pedida"""
        h, log = self.held, c["log"]
        hc = self.cfg.get("handover", {})
        art = h["label"]
        self.status("delivering", f"Vou te levar {art}.")
        self.say(f"Vou te levar {art}.")
        self.speed(self.cfg.get("carry", {}).get("speed_percent", 50))
        t0 = self.now()
        ok = False
        if "person" in dest:
            px, py = map(float, dest["person"][:2])
            r = self.gt
            base = math.atan2(r[1] - py, r[0] - px) if r else 0.0
            dist = float(hc.get("distance", 0.8))
            for k, da in enumerate((0.0, 0.5, -0.5, 1.0, -1.0, 1.6, -1.6)):
                a = base + da
                gx, gy = px + dist * math.cos(a), py + dist * math.sin(a)
                if self.navigate(gx, gy, a + math.pi, watch=self.held_ok):
                    ok = True
                    break
                if not self.held_ok():
                    break
            if ok:
                self.turn_to(math.atan2(py - self.gt[1], px - self.gt[0]))
                log["handover_dist"] = round(math.hypot(px - self.gt[0], py - self.gt[1]), 2)
        else:
            x, y, yaw = map(float, dest["pose"][:3])
            ok = self.navigate(x, y, yaw, watch=self.held_ok) and self.turn_to(yaw)
        self.speed(0.0)
        log["deliver_nav_s"] = round(self.now() - t0, 1)
        if not self.held_ok():
            self.dropped(log)
            return False
        if not ok:
            self.status("nav_failed", f"Não consigo chegar até você com {art}.")
            self.say(f"Desculpe, não consigo chegar até você com {art}.")
            log["result"] = "deliver_nav_failed"
            return False
        return True

    def d_ofrecer(self, c):
        """offering: brazo estirado, espera "gracias" u `offer_wait` s y abre la mano"""
        h, S, log = self.held, self.sam, c["log"]
        hc = self.cfg.get("handover", {})
        art = h["label"]
        s = h["side"]
        S.offer(s, hc.get("offer_at", [0.40, 0.14, 0.92]))
        self.head(0.0, -0.15)
        self.offering = threading.Event()
        self.status("offering", f"Aqui está {art}.")
        self.say(f"Aqui está {art}. Pode pegar quando quiser.")
        t0, wait = self.now(), float(hc.get("offer_wait", 30.0))
        wall_end = time.time() + 4 * wait + 10.0        # por si el reloj de la simulación se detiene
        while not self.offering.is_set() and self.now() < t0 + wait and time.time() < wall_end:
            time.sleep(0.05)
        taken = self.offering.is_set()
        self.offering = None
        log["taken_by_word"] = taken
        self.hand_over(log)
        return True

    def turn_to(self, yaw, tol=0.04, timeout=20.0):
        t0 = self.now()
        while self.now() < t0 + timeout:
            e = FA.wrap(yaw - self.gt[2])
            if abs(e) < tol:
                break
            self.cmd(0.0, max(-0.6, min(0.6, 1.5 * e)) or 0.1)
            self.wait(0.1)
        self.cmd(0.0, 0.0)
        return abs(FA.wrap(yaw - self.gt[2])) < 3 * tol

    def hand_over(self, log):
        h, S = self.held, self.sam
        if h["attached"]:
            S.detach(h["name"])
        S.open_hand(h["side"])
        self.wait(1.5)
        self.held = None
        log["result"] = "delivered"
        self.say("Aproveite!")
        self.status("delivered", f"Te entreguei {h['label']}.")
        S.carry(h["side"])
        S.arm_rest(h["side"])
        if self.cfg.get("handover", {}).get("restock", True):
            self.wait(1.0)
            S.restock(h["name"], h["home"])
            log["restock"] = True

    def release(self, log):
        h = self.held
        if not h:
            self.status("released", "Não tenho nada na mão.")
            return
        if h["attached"]:
            self.sam.detach(h["name"])
        self.sam.open_hand(h["side"])
        self.held = None
        log["result"] = "released"
        self.say(f"Aqui está {h['label']}.")
        self.wait(1.0)
        self.sam.arm_rest(h["side"])
        self.status("released", "Soltei.")

    # ---------------------------------------------------------------- basurero
    def bins(self):
        """basureros de config/house.yaml: lista [{name, room, xy, hand, drop, nav}] (build_scene.py) o
        diccionario {cuarto: {pos|xy, drop}} / {cuarto: [x, y]}; `drop` = pose del base_footprint de Ervin para
        soltar con la mano `hand` (basurero en bin_release de esa mano)"""
        raw = self.house.get("bins") or {}
        items = raw.items() if isinstance(raw, dict) else [(b.get("room") or b.get("name"), b) for b in raw]
        out = {}
        for k, v in items:
            if isinstance(v, dict):
                pos = v.get("xy") or v.get("pos") or v.get("position")
                out[k] = {"pos": list(pos[:2]), "drop": v.get("drop") or v.get("pose"), "hand": v.get("hand", "R"),
                          "name": v.get("name") or f"basurero_{k}", "nav": v.get("nav")}
            elif isinstance(v, (list, tuple)):
                out[k] = {"pos": list(v[:2]), "drop": None, "hand": "R", "name": f"basurero_{k}"}
        return out

    def b_ir(self, c, room):
        """delivering: Nav2 + aproximación fina a la pose de soltar del basurero del cuarto"""
        h, log = self.held, c["log"]
        bins = self.bins()
        key = room if room in bins else next((k for k in bins if intents.norm(k) == intents.norm(room)), None)
        if key is None:
            self.abort(log, f"Não conheço a lixeira {FT.PT_ROOM.get(room, 'de ' + str(room))}.", "nav_failed")
            return False
        b = bins[key]
        bx, by = b["pos"]
        rel = self.cfg.get("bin_release", [0.42, 0.30])
        sg = -1 if h["side"] == "R" else 1
        if b.get("drop"):
            dx, dy, yaw = b["drop"][0], b["drop"][1], math.radians(b["drop"][2])
            if b.get("hand", "R") != h["side"]:
                # la pose es para la otra mano: mismo sitio (libre), girado para que el basurero quede del otro lado
                beta = math.atan2(rel[1], rel[0])
                yaw += 2 * beta if h["side"] == "R" else -2 * beta
        else:   # mirando hacia el basurero desde donde está SAM, con el basurero del lado de la mano
            yaw = math.atan2(by - self.gt[1], bx - self.gt[0])
            co, s_ = math.cos(yaw), math.sin(yaw)
            dx, dy = bx - (co * rel[0] - s_ * sg * rel[1]), by - (s_ * rel[0] + co * sg * rel[1])
        T = np.eye(4)
        T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
        T[:2, 3] = [dx, dy]
        goal = self.axle_goal(T)
        log["bin_goal"] = [round(v, 3) for v in goal]
        self.status("delivering", f"Levo {h['label']} para a lixeira {FT.PT_ROOM.get(key, 'de ' + key)}.")
        self.say(f"Levo {h['label']} para o lixo.")
        self.speed(self.cfg.get("carry", {}).get("speed_percent", 50))
        nav = b.get("nav") or (list(FA.pose_behind(goal, 0.35)[:2]) + [math.degrees(goal[2])])
        ok = self.staged(nav, goal, log, "bin_approach", watch=self.held_ok)
        self.speed(0.0)
        if not self.held_ok():
            self.dropped(log)
            return False
        if not ok:
            self.abort(log, "Não consigo chegar à lixeira.", "nav_failed")
            return False
        c["bin"], c["bin_nav"] = b, nav
        return True

    def b_soltar(self, c):
        """released: abre la mano sobre la boca del basurero (postura de Ervin) y mira si cayó adentro"""
        h, S, SK, log, b = self.held, self.sam, self.SK, c["log"], c["bin"]
        hb = S.sim.getObject(f"/{b['name']}", {"noError": True})
        if hb == -1:
            S.open_hand(h["side"])
            if h["attached"]:
                S.detach(h["name"])
            inside = None
        else:
            inside = S.release_over_bin(h["name"], h["side"], hb, SK.BH.BIN, detach=h["attached"])
        c["released"] = h
        self.held = None
        S.arm_rest(h["side"])
        log["result"] = "released"
        log["in_bin"] = inside
        log["release_point"] = getattr(S, "release_point", None)
        txt = "Pronto, no lixo." if inside else ("Caiu fora da lixeira." if inside is False else "Soltei.")
        if c.get("clearing"):          # despejando un mueble: no es el final del pedido (el bridge espera `released`)
            txt = (f"{h['label'].capitalize()}, no lixo." if inside else
                   f"{h['label'].capitalize()} caiu fora da lixeira." if inside is False else txt)
            self.say(txt)
            self.status("binned", txt, in_bin=inside, object=h["name"])
            return True
        self.say(txt)
        self.status("released", txt, in_bin=inside)
        return True

    def b_reponer(self, c):
        """atrás por la recta, relocalizar y (pruebas) devolver el objeto a su mueble"""
        h, S, log = c["released"], self.sam, c["log"]
        self.back_out(c["bin_nav"], log, "bin_back_off_m")
        self.relocalize(log, "basurero")
        if c.get("clearing"):          # despejar: se queda en el basurero (reponer: "repón los objetos")
            self.binned.append((c["place"], h["name"], h["home"]))
        elif self.cfg.get("handover", {}).get("restock", True):     # para el siguiente pedido (pruebas)
            self.wait(1.0)
            S.restock(h["name"], h["home"])
            log["restock"] = True
        return True

    # ---------------------------------------------------------------- despejar un mueble
    def on_surface(self, obj, place):
        """¿el objeto sigue encima del mueble? (no en el basurero ni en el piso)"""
        S = self.sam
        S.relocate(place, self.cfg["places"][place].get("scene_alias"))
        h = S.handle(obj)
        if h == -1:
            return False
        x, y, z = S.sim.getObjectPosition(h, S.sim.handle_world)
        PL = S.PL
        m = 0.15
        return (PL["x"][0] - m <= x <= PL["x"][1] + m and PL["y"][0] - m <= y <= PL["y"][1] + m
                and z > float(PL.get("top", 0.3)) - 0.12)

    def clear_surface(self, place, deliver, log):
        """«limpia la mesa» / «limpia el sofá»: cada objeto que haya encima, uno por uno, al basurero del cuarto (un
        árbol por objeto: así cada uno cabe en Groot2 gratis, ≤ 20 nodos)"""
        if place not in self.cfg["places"]:
            self.abort(log, f"Não sei limpar {place}.", "unreachable")
            return
        room = deliver.get("bin") or intents.SURFACE_BIN.get(place, "cocina")
        pname = self.cfg["places"][place]["name"]
        objs = [o for (o, p) in self.SK.MODELS if p == place and o in self.cfg["objects"]]
        todo = [o for o in objs if self.on_surface(o, place)]
        log.update(clear=place, bin=room, objetos_encima=todo, objetos=[])
        limpio = "limpo" if pname.startswith("o ") else "limpa"
        if not todo:
            self.abort(log, f"{pname[0].upper() + pname[1:]} já está {limpio}: não há nada em cima.", "not_found")
            return
        names = " e ".join(self.cfg["objects"][o]["name"] for o in todo)
        self.status("going", f"Vou limpar {pname}: {names} para o lixo.", place=place, clear=todo)
        self.say(f"Vou limpar {pname}. Jogo {names} no lixo.")
        done = []
        for k, obj in enumerate(todo):
            sub = {"t": self.now(), "object": obj}
            c = {"obj": obj, "place": place, "log": sub, "announce": False, "clearing": True,
                 "n": int(self.cfg.get("grasp_attempts", 3))}
            ok = FT.run_tree(FT.build(self, c, {"bin": room}), c, groot=self.groot)
            sub["duration_s"] = round(self.now() - sub["t"], 1)
            log["objetos"].append(sub)
            if not ok:
                log["result"] = sub.get("result", "error")
                return                       # el paso que falló ya avisó (no pude coger, se cayó…)
            done.append(obj)
        log["result"] = "released"
        txt = f"Pronto, {pname} ficou {limpio}."
        self.say(txt)
        self.status("released", txt, cleared=done)

    def restock_all(self, log):
        """«repón los objetos»: lo que se botó al despejar vuelve a su sitio (para repetir la demo)"""
        S = self.sam
        n = 0
        for place, name, M in self.binned:
            S.relocate(place, self.cfg["places"][place].get("scene_alias"))
            S.restock(name, M)
            n += 1
        self.binned = []
        log.update(result="restocked", n=n)
        txt = f"Recoloquei {n} objeto{'s' if n != 1 else ''} no lugar." if n else "Não há nada para recolocar."
        self.say(txt)
        self.status("released", txt, restocked=n)


def main():
    rclpy.init()
    node = FetchNode()
    import sam_skills as SK                     # noqa: E402  (sam_manipulacion/tools)
    SK.time = SimClock(node)                    # esperas de sam_skills en tiempo de simulación
    node.SK = SK
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    t0 = time.time()
    while not node.have_clock and time.time() < t0 + 30:
        time.sleep(0.1)
    node.sam = make_house_sam(SK, node, node.port, node.out_dir, photos=node.photos)
    node.sam.flat_drop_dz = float(node.cfg.get("bin_drop_dz_flat", -0.06))
    ex.add_node(node.sam.node)
    if not node.sam.node.mg.wait_for_server(timeout_sec=30):
        node.get_logger().warn("move_group no responde (move_action): los brazos que usan MoveIt fallarán")
    node.get_logger().info(f"manipulación de Ervin conectada (CoppeliaSim {node.port}); eje de las ruedas en "
                           f"{np.round(node.sam.axle_offset(), 3).tolist()} del base_footprint de Ervin")
    try:
        while rclpy.ok():
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
