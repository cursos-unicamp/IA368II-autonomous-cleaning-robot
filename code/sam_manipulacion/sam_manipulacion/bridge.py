"""Puente CoppeliaSim ↔ ROS 2 para la manipulación de SAM (ZMQ remote API, modo paso a paso).

La escena es la fuente de verdad: el puente nunca inventa estado, sólo lee lo que hay en CoppeliaSim.

En cada paso de la simulación (un único hilo habla con CoppeliaSim; el cliente ZMQ no es seguro entre hilos):
  1. escribe en las juntas el punto de trayectoria que toca en ese instante (tiempo de simulación);
  2. sim.step() → la simulación avanza exactamente un paso y espera al puente (no se pierde ningún estado);
  3. lee todas las juntas y publica /pepper/joint_states, /clock y TF odom → base_footprint con el mismo sello.

Acciones (los mismos nombres que en Gazebo, para reutilizar MoveIt y las herramientas de pick):
  /pepper/{LeftArm,RightArm,Head,Pelvis,LeftHand,RightHand}_controller/follow_joint_trajectory
Las manos tienen las 12 juntas de la escena: [L|R]{Index,Middle,Ring,Thumb}{Abd,Prox,Dist}.

Lectura y escritura EN LOTE: al conectarse, el puente crea en la escena un script de personalización (alias
sam_bridge_lote, se borra al salir) con bridgeRead/bridgeApply, y cada paso hace UNA llamada para leer las 39 juntas
(posición, velocidad, tiempo y pose de SAM) y otra para escribir los objetivos. Antes eran ~100 llamadas ZMQ sueltas
por paso (28–35 ms de los 50 ms del paso: la simulación iba a 0,44× en la casa). Si el script no se puede crear, usa
las llamadas sueltas.

Cámaras (config/cameras.yaml; sensores cam_<nombre> creados por tools/add_cameras.py): cada round(20/rate_hz)
pasos se renderizan y se publican en <topic>/{image_raw, depth/image_raw, depth/camera_info, depth/points}, en el
marco óptico del URDF, con el sello del paso en que se renderizaron.

Resultado de una acción: SUCCESSFUL si al terminar la trayectoria (más `goal_time` de margen) todas las juntas
están a menos de `goal_tolerance`; si no, GOAL_TOLERANCE_VIOLATED con el error en el texto. Las manos sólo
informan el error (un dedo frenado por el objeto es lo esperado al agarrar).
"""
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus  # noqa: F401  (tipos de estado para quien lea el código)
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2, PointField
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint

from ament_index_python.packages import get_package_share_directory

ARM = ("ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw")
FINGERS = ("Index", "Middle", "Ring", "Thumb")
PARTS = ("Abd", "Prox", "Dist")
CONTROLLERS = {
    "LeftArm": [f"L{j}" for j in ARM],
    "RightArm": [f"R{j}" for j in ARM],
    "Head": ["HeadYaw", "HeadPitch"],
    "Pelvis": ["HipRoll", "HipPitch", "KneePitch"],
    "LeftHand": [f"L{f}{p}" for f in FINGERS for p in PARTS],
    "RightHand": [f"R{f}{p}" for f in FINGERS for p in PARTS],
}
HANDS = ("LeftHand", "RightHand")
RZ_PI = np.diag([-1.0, -1.0, 1.0, 1.0])   # giro de 180° en z: sensor de CoppeliaSim ↔ marco óptico de ROS


def stamp(t):
    """Segundos de simulación → Time. Se redondea en nanosegundos totales: con floor(t) por separado, un
    t = 32,9999999 daba sec 32 + nanosec 0 (retroceso de casi 1 s)."""
    from builtin_interfaces.msg import Time
    ns = int(round(t * 1e9))
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


def dur(d):
    return d.sec + d.nanosec * 1e-9


def quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class Trajectory:
    """Trayectoria en curso de un controlador, en tiempo de simulación."""

    def __init__(self, ctrl, names, points, t0, start_pos):
        self.ctrl, self.names = ctrl, names
        # se antepone el punto actual en t = 0 si la trayectoria no empieza en 0
        self.t = [0.0] + [dur(p.time_from_start) for p in points]
        self.q = [np.asarray(start_pos)] + [np.asarray(p.positions, float) for p in points]
        self.v = [np.zeros(len(names))] + [np.asarray(p.velocities, float) if len(p.velocities) == len(names)
                                            else None for p in points]
        if self.t[1] <= 1e-9:   # el primer punto ya es t = 0: se descarta el agregado
            self.t, self.q, self.v = self.t[1:], self.q[1:], self.v[1:]
        self.t0 = t0
        self.done = threading.Event()
        self.cancel = False
        self.result = None
        self.last_error = None

    @property
    def t_end(self):
        return self.t0 + self.t[-1]

    def sample(self, now):
        """Posición deseada en `now` (Hermite cúbico si hay velocidades, lineal si no)."""
        s = now - self.t0
        if s <= self.t[0]:
            return self.q[0]
        if s >= self.t[-1]:
            return self.q[-1]
        k = max(i for i in range(len(self.t)) if self.t[i] <= s)
        t0, t1 = self.t[k], self.t[k + 1]
        h = t1 - t0
        u = (s - t0) / h
        q0, q1 = self.q[k], self.q[k + 1]
        v0, v1 = self.v[k], self.v[k + 1]
        if v0 is None or v1 is None:
            return q0 + (q1 - q0) * u
        h00, h10, h01, h11 = 2 * u**3 - 3 * u**2 + 1, u**3 - 2 * u**2 + u, -2 * u**3 + 3 * u**2, u**3 - u**2
        return h00 * q0 + h10 * h * v0 + h01 * q1 + h11 * h * v1


class SamBridge(Node):
    def __init__(self):
        super().__init__("sam_bridge")
        p = self.declare_parameter
        self.port = p("port", 23000).value
        self.start_sim = p("start_simulation", True).value
        self.stop_on_exit = p("stop_on_exit", True).value
        self.rtf = p("real_time_factor", 0.0).value          # 0 = tan rápido como se pueda
        self.goal_tol = p("goal_tolerance", 0.05).value       # rad
        self.goal_time = p("goal_time", 1.0).value            # s de simulación de margen al final
        # En la casa de Kevin, sam_ros2.lua ya publica TF odom → base_footprint (odometría de las ruedas): no duplicar
        self.pub_odom_tf = p("publish_odom_tf", True).value
        self.pub_clock = p("publish_clock", True).value
        # Las nubes salen en el marco MEDIDO de cada cámara (<óptico>_medido, TF desde base_footprint con la pose
        # real del sensor en la escena), no en el del URDF: si la cadena del brazo cede bajo la mano (Bullet), la
        # nube igual cae donde está.
        self.measured_cam = p("use_measured_camera_pose", True).value
        export = p("export", os.path.join(get_package_share_directory("sam_manipulacion"),
                                          "config", "sam_export.json")).value
        self.ex = json.load(open(export))
        self.T_sam_bf = np.array(self.ex["T_sam_base_footprint"])
        import yaml
        cams = p("cameras", os.path.join(get_package_share_directory("sam_manipulacion"), "config", "cameras.yaml")).value
        self.cams = (yaml.safe_load(open(cams)) or {}).get("cameras", {}) if cams else {}
        # camaras: "" = todas a su rate_hz; "depth_cerca:5" = sólo esas, con esa frecuencia (Hz de simulación). El
        # pick sólo usa la de la cabeza y el detector la lee a 2 Hz: las de las muñecas costaban 10 ms por imagen.
        sel = p("camaras", "").value.strip()
        if sel:
            want = dict(x.split(":") if ":" in x else (x, None) for x in sel.replace(" ", "").split(",") if x)
            self.cams = {n: c for n, c in self.cams.items() if n in want}
            for n, r in want.items():
                if r and n in self.cams:
                    self.cams[n]["rate_hz"] = float(r)
        self.cam_pub = {}
        for name, c in self.cams.items():
            t = c["topic"]
            self.cam_pub[name] = {"rgb": self.create_publisher(Image, f"{t}/image_raw", 2),
                                  "depth": self.create_publisher(Image, f"{t}/depth/image_raw", 2),
                                  "info": self.create_publisher(CameraInfo, f"{t}/depth/camera_info", 2),
                                  "points": self.create_publisher(PointCloud2, f"{t}/depth/points", 2)}
            c["optical"] = c["frame"].replace("_frame", "") + "_optical_frame"
            W, H = c["width"], c["height"]
            f = (max(W, H) / 2) / math.tan(math.radians(c["fov_deg"]) / 2)
            c["K"] = (f, f, (W - 1) / 2, (H - 1) / 2)
            u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
            c["ray"] = ((u - c["K"][2]) / f, (v - c["K"][3]) / f)

        self.js_pub = self.create_publisher(JointState, "/pepper/joint_states", 50)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.tf = TransformBroadcaster(self)
        self.lock = threading.Lock()
        self.active = {}          # controlador → Trajectory
        self.pending = []         # trayectorias nuevas (las aplica el hilo de la simulación)
        self.sim_time = 0.0
        self.positions = {}
        self.ready = threading.Event()
        self.running = True
        cbg = ReentrantCallbackGroup()
        self.servers = [ActionServer(self, FollowJointTrajectory, f"/pepper/{c}_controller/follow_joint_trajectory",
                                     execute_callback=self._make_exec(c), goal_callback=self._make_goal(c),
                                     cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=cbg)
                        for c in CONTROLLERS]
        self.thread = threading.Thread(target=self._sim_loop, daemon=True)
        self.thread.start()

    # ---------------------------------------------------------------- acciones (hilos del ejecutor)
    def _make_goal(self, ctrl):
        def cb(goal):
            names = list(goal.trajectory.joint_names)
            bad = [n for n in names if n not in CONTROLLERS[ctrl]]
            if bad or not goal.trajectory.points:
                self.get_logger().error(f"{ctrl}: meta rechazada (juntas ajenas {bad} o sin puntos)")
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT
        return cb

    def _make_exec(self, ctrl):
        def cb(handle):
            self.ready.wait()
            tr = handle.request.trajectory
            names = list(tr.joint_names)
            with self.lock:
                start = [self.positions[n] for n in names]
                traj = Trajectory(ctrl, names, tr.points, self.sim_time, start)
                self.pending.append(traj)
            res = FollowJointTrajectory.Result()
            while not traj.done.wait(0.05):
                if handle.is_cancel_requested:
                    traj.cancel = True
                if not rclpy.ok():
                    break
                fb = FollowJointTrajectory.Feedback()
                fb.joint_names = names
                with self.lock:
                    now = self.sim_time
                    act = [self.positions[n] for n in names]
                des = traj.sample(now)
                fb.header.stamp = stamp(now)
                fb.desired = JointTrajectoryPoint(positions=list(map(float, des)))
                fb.actual = JointTrajectoryPoint(positions=act)
                fb.error = JointTrajectoryPoint(positions=[float(a - d) for a, d in zip(act, des)])
                handle.publish_feedback(fb)
            code, text = traj.result or (FollowJointTrajectory.Result.INVALID_GOAL, "sin resultado")
            res.error_code, res.error_string = code, text
            if traj.cancel:
                handle.canceled()
            elif code == FollowJointTrajectory.Result.SUCCESSFUL:
                handle.succeed()
            else:
                handle.abort()
            return res
        return cb

    # ---------------------------------------------------------------- hilo de la simulación
    def _sim_loop(self):
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        try:
            client = RemoteAPIClient(port=self.port)
            sim = client.require("sim")
            self.sim = sim
            sam = sim.getObject(self.ex["robot"])
            alias = {}
            for h in sim.getObjectsInTree(sam, sim.sceneobject_joint):
                alias.setdefault(sim.getObjectAlias(h, 0), h)
            H = {}
            for c, names in CONTROLLERS.items():
                for n in names:
                    if c in HANDS:
                        side = "Left" if c == "LeftHand" else "Right"
                        path = [j["coppelia"] for j in self.ex["manos"][side]["joints"] if j["name"] == n][0]
                        H[n] = sim.getObject(path)
                    else:
                        H[n] = alias[n]
            self.H = H
            self.sign = {n: self.ex["signos"].get(n, 1) for n in H}
            self.names = list(H)
            if sim.getSimulationState() == sim.simulation_stopped and self.start_sim:
                sim.setStepping(True)
                sim.startSimulation()
            elif sim.getSimulationState() != sim.simulation_stopped:
                sim.setStepping(True)
            self.dt = sim.getSimulationTimeStep()
            self.batch = None
            self.get_logger().info(f"CoppeliaSim en el puerto {self.port}: {len(H)} juntas, paso "
                                   f"{sim.getSimulationTimeStep() * 1000:.0f} ms")
            self.cam_h = {}
            sensors = {sim.getObjectAlias(h, 0): h for h in sim.getObjectsInTree(sam, sim.sceneobject_visionsensor)}
            for name, c in self.cams.items():
                if f"cam_{name}" in sensors:
                    self.cam_h[name] = sensors[f"cam_{name}"]
                    c["every"] = max(1, round(1.0 / (c["rate_hz"] * sim.getSimulationTimeStep())))
                else:
                    self.get_logger().warn(f"cámara {name}: no hay sensor cam_{name} en la escena (add_cameras.py)")
            self.get_logger().info(f"cámaras: {sorted(self.cam_h)}")
            self.batch = self._make_batch(sim, sam)
            self.get_logger().info("lectura/escritura en lote: " + ("sí" if self.batch else "no (llamadas sueltas)"))
            self.step_n = 0
            self._read(sim, sam)
            self.ready.set()
            wall0, sim0 = time.time(), self.sim_time
            while self.running and rclpy.ok():
                self._apply(sim)
                sim.step()
                self.step_n += 1
                self._read(sim, sam)
                self._cameras(sim)
                self._finish()
                if self.rtf > 0:
                    ahead = (self.sim_time - sim0) / self.rtf - (time.time() - wall0)
                    if ahead > 0:
                        time.sleep(ahead)
        except Exception as e:  # noqa: BLE001
            self.get_logger().fatal(f"hilo de la simulación: {e!r}")
            self.running = False
        finally:
            try:
                if self.stop_on_exit:
                    self.sim.stopSimulation()
            except Exception:  # noqa: BLE001
                pass
            try:
                if getattr(self, "batch", None):
                    self.sim.removeObjects([self.batch])
            except Exception:  # noqa: BLE001
                pass

    BATCH_LUA = """
function bridgeRead(hs, sam)
  local p, v = {}, {}
  for i = 1, #hs do p[i] = sim.getJointPosition(hs[i]); v[i] = sim.getJointVelocity(hs[i]) end
  return p, v, sim.getSimulationTime(), sim.getObjectMatrix(sam, sim.handle_world)
end
function bridgeApply(hs, qs)
  for i = 1, #hs do sim.setJointTargetPosition(hs[i], qs[i]) end
end
"""

    def _make_batch(self, sim, sam):
        """Script de personalización con bridgeRead/bridgeApply (ver docstring del módulo); None si no se puede."""
        try:
            old = sim.getObject("/sam_bridge_lote", {"noError": True})
            if old != -1:
                sim.removeObjects([old])
            h = sim.createScript(sim.scripttype_customization, self.BATCH_LUA)
            sim.setObjectAlias(h, "sam_bridge_lote")
            self.hl = [self.H[n] for n in self.names]
            try:
                sim.initScript(h)
            except Exception:  # noqa: BLE001
                pass
            for k in range(20):          # el script se inicializa en la siguiente vuelta del bucle de CoppeliaSim
                try:
                    sim.callScriptFunction("bridgeRead", h, self.hl, sam)
                    return h
                except Exception:  # noqa: BLE001
                    if k == 19:
                        raise
                    time.sleep(0.1)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"sin lectura en lote: {e!r}")
            return None

    def _apply(self, sim):
        with self.lock:
            for tr in self.pending:
                old = self.active.get(tr.ctrl)
                if old is not None:
                    old.result = (FollowJointTrajectory.Result.INVALID_GOAL, "reemplazada por otra meta")
                    old.done.set()
                self.active[tr.ctrl] = tr
            self.pending.clear()
            now = self.sim_time + self.dt   # el objetivo es para el final del paso
            hs, qs = [], []
            for c, tr in list(self.active.items()):
                if tr.cancel:
                    for n in tr.names:  # se queda donde está
                        hs.append(self.H[n])
                        qs.append(self.positions[n] * self.sign[n])
                    tr.result = (FollowJointTrajectory.Result.SUCCESSFUL, "cancelada")
                    tr.done.set()
                    del self.active[c]
                    continue
                q = tr.sample(now)
                for n, v in zip(tr.names, q):
                    hs.append(self.H[n])
                    qs.append(float(v) * self.sign[n])
        if not hs:
            return
        if self.batch:
            sim.callScriptFunction("bridgeApply", self.batch, hs, qs)
        else:
            for h, v in zip(hs, qs):
                sim.setJointTargetPosition(h, v)

    def _read(self, sim, sam):
        if self.batch:
            P, V, t, m = sim.callScriptFunction("bridgeRead", self.batch, self.hl, sam)
            pos = {n: P[i] * self.sign[n] for i, n in enumerate(self.names)}
            vel = {n: V[i] * self.sign[n] for i, n in enumerate(self.names)}
        else:
            t = sim.getSimulationTime()
            pos = {n: sim.getJointPosition(h) * self.sign[n] for n, h in self.H.items()}
            vel = {n: sim.getJointVelocity(h) * self.sign[n] for n, h in self.H.items()}
            m = sim.getObjectMatrix(sam, sim.handle_world)
        T = np.vstack([np.array(m).reshape(3, 4), [0, 0, 0, 1]]) @ self.T_sam_bf
        self.T_w_bf = T
        with self.lock:
            self.sim_time, self.positions = t, pos
        st = stamp(t)
        if self.pub_clock:
            self.clock_pub.publish(Clock(clock=st))
        js = JointState()
        js.header.stamp = st
        js.name = self.names
        js.position = [pos[n] for n in self.names]
        js.velocity = [vel[n] for n in self.names]
        self.js_pub.publish(js)
        if not self.pub_odom_tf:
            return
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = st, "odom", "base_footprint"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, T[:3, 3])
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = quat(T[:3, :3])
        self.tf.sendTransform(tf)

    def _cameras(self, sim):
        for name, h in self.cam_h.items():
            c = self.cams[name]
            if self.step_n % c["every"]:
                continue
            t0 = time.time()
            sim.handleVisionSensor(h)
            img, res = sim.getVisionSensorImg(h)
            dep, _ = sim.getVisionSensorDepth(h, 1)           # opción 1: metros
            W, H = res
            # CoppeliaSim entrega las filas de abajo hacia arriba
            rgb = np.frombuffer(img, np.uint8).reshape(H, W, 3)[::-1]
            z = np.frombuffer(dep, np.float32).reshape(H, W)[::-1].copy()
            z[(z >= c["far"] * 0.999) | (z <= c["near"])] = np.nan
            st = stamp(self.sim_time)
            pub = self.cam_pub[name]
            frame = c["optical"]
            if self.measured_cam:
                Ts = np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
                T = np.linalg.inv(self.T_w_bf) @ Ts @ RZ_PI          # sensor de CoppeliaSim → óptico de ROS
                frame = c["optical"] + "_medido"
                tf = TransformStamped()
                tf.header.stamp, tf.header.frame_id, tf.child_frame_id = st, "base_footprint", frame
                (tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z) = map(float, T[:3, 3])
                (tf.transform.rotation.x, tf.transform.rotation.y,
                 tf.transform.rotation.z, tf.transform.rotation.w) = quat(T[:3, :3])
                self.tf.sendTransform(tf)
            m = Image(height=H, width=W, encoding="rgb8", step=3 * W, data=rgb.tobytes())
            m.header.stamp, m.header.frame_id = st, frame
            pub["rgb"].publish(m)
            d = Image(height=H, width=W, encoding="32FC1", step=4 * W, data=z.tobytes())
            d.header = m.header
            pub["depth"].publish(d)
            fx, fy, cx, cy = c["K"]
            info = CameraInfo(height=H, width=W, distortion_model="plumb_bob", d=[0.0] * 5,
                              k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                              r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                              p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
            info.header = m.header
            pub["info"].publish(info)
            if pub["points"].get_subscription_count() > 0:
                rx, ry = c["ray"]
                cloud = np.empty((H, W), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
                cloud["x"], cloud["y"], cloud["z"] = rx * z, ry * z, z
                packed = (rgb[..., 0].astype(np.uint32) << 16) | (rgb[..., 1].astype(np.uint32) << 8) | rgb[..., 2]
                cloud["rgb"] = packed.view(np.float32)
                pc = PointCloud2(height=H, width=W, is_dense=False, is_bigendian=False, point_step=16,
                                 row_step=16 * W, data=cloud.tobytes(),
                                 fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                         for i, n in enumerate(("x", "y", "z", "rgb"))])
                pc.header = m.header
                pub["points"].publish(pc)
            c["ms"] = 1000 * (time.time() - t0)

    def _finish(self):
        with self.lock:
            for c, tr in list(self.active.items()):
                if self.sim_time < tr.t_end:
                    continue
                err = {n: self.positions[n] - float(q) for n, q in zip(tr.names, tr.q[-1])}
                worst = max(err, key=lambda n: abs(err[n]))
                ok = abs(err[worst]) <= self.goal_tol
                if not ok and c not in HANDS and self.sim_time < tr.t_end + self.goal_time:
                    continue   # todavía puede llegar
                text = f"error máx {err[worst]:+.3f} rad en {worst}"
                if ok or c in HANDS:
                    tr.result = (FollowJointTrajectory.Result.SUCCESSFUL, text)
                else:
                    tr.result = (FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED, text)
                    self.get_logger().warn(f"{c}: {text}")
                tr.done.set()
                del self.active[c]   # el objetivo se queda en el último punto (la junta lo sostiene)


def main():
    rclpy.init()
    node = SamBridge()
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.thread.join(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
