"""Detector de objetos sobre la mesa/barra con la cámara de la cabeza + mirada (capa 1, sin IA).

    ros2 run sam_manipulacion detector            # con sam_bridge corriendo

Cada `period` s toma la última nube de `cloud` (por defecto la cámara de cerca de la cabeza), la lleva a
base_footprint (TF; el puente la publica en el marco medido de la cámara), quita los puntos del propio robot
(cápsulas alrededor de antebrazos y manos, desde la TF) y llama a percepcion.detect.

Publica:
  /sam/objetos           std_msgs/String, JSON: {"stamp", "estable", "superficie", "objetos": [...]}
                         (centro, tamaño, yaw, clase, punto de agarre, en base_footprint)
  /sam/objetos_markers   visualization_msgs/MarkerArray (RViz)

Mirada (`mirada: true`): con el objetivo (el objeto pedido en /sam/objetivo — una clase o "" = el más cercano)
fuera del centro de la imagen, mueve la cabeza (/pepper/Head_controller) para centrarlo; sin objetos, barre
HeadYaw entre ±`sweep_yaw`. «estable» = la cabeza está quieta y el objetivo a < `center_tol` del centro: sólo
entonces la medición vale para agarrar (en el borde del campo el objeto se ve en parte: 16–19 mm de error).
"""
import json
import math
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from sam_manipulacion import percepcion as PC

ROBOT_PARTS = (  # (marco de inicio, marco de fin, radio) — cápsulas que tapan al propio robot
    ("LElbow", "l_wrist", 0.05), ("RElbow", "r_wrist", 0.05),
    ("l_wrist", "l_ah_palm", 0.10), ("r_wrist", "r_ah_palm", 0.10),
    # con el torso inclinado (lugares bajos: 43°) el pecho, la cabeza y los brazos quedan sobre el borde del mueble: el
    # pecho salía como «botella_de_pie» de 30 cm en x 0,31 frente al sofá
    ("Hip", "torso", 0.13), ("torso", "Neck", 0.13), ("Head", "Head", 0.12),
    ("LBicep", "LElbow", 0.06), ("RBicep", "RElbow", 0.06)) + tuple(
    # dedos de la Amazing Hand: de la palma a cada falange distal (+ la yema, 4–5 cm más allá). Sin esto, con la mano
    # extendida sobre la mesa las yemas salían como «platano» (2026-11-26, árbol de comportamiento en la cocina)
    (f"{h}_ah_palm", f"{h}_ah_{f}_distal", 0.065) for h in ("l", "r") for f in ("index", "middle", "ring", "thumb"))
COLORS = {"caja": (0.9, 0.2, 0.2), "bola_papel": (0.9, 0.9, 0.9), "platano": (0.95, 0.85, 0.2),
          "botella_de_pie": (0.2, 0.5, 0.9), "botella_acostada": (0.2, 0.7, 0.9)}
# etiqueta en RViz (portugués, 2026-12-02); las clases del modelo no cambian. Sin acentos y una palabra por línea:
# el texto de RViz no tiene acentos y dibuja cada espacio como un hueco enorme
LABEL_PT = {"caja": "caixa", "bola_papel": "bola de papel", "platano": "banana", "botella_de_pie": "garrafa em pe",
            "botella_acostada": "garrafa deitada"}


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def seg_dist(P, a, b):
    ab = b - a
    t = np.clip(((P - a) @ ab) / max(float(ab @ ab), 1e-9), 0, 1)
    return np.linalg.norm(P - (a + t[:, None] * ab), axis=1)


class Detector(Node):
    def __init__(self):
        super().__init__("sam_detector")
        p = self.declare_parameter
        self.cloud_topic = p("cloud", "/pepper/camera/depth_cerca/depth/points").value
        self.period = p("period", 0.5).value
        self.stride = p("stride", 2).value               # 1 de cada `stride` píxeles en cada eje
        self.gaze = p("mirada", True).value
        self.sweep_yaw = p("sweep_yaw", 0.6).value
        self.pitch0 = p("head_pitch", 0.0).value
        self.center_tol = math.radians(p("center_tol_deg", 6.0).value)
        # objetivo sólo entre lo que el brazo puede alcanzar (la casa tiene un plátano visual, sin física, a 0,93 m)
        self.target_range = p("target_range", 0.6).value
        # con la cabeza en un tope (la cámara de cerca va inclinada 0,5 rad hacia abajo: la parte de arriba de una
        # botella de pie sobre la barra queda a −43° y HeadPitch llega a −40°) basta con que el objeto esté a
        # < edge_tol del centro: se ve entero (los errores de 16–19 mm eran a ~21°)
        self.edge_tol = math.radians(p("edge_tol_deg", 12.0).value)
        self.yaw_lim = (-2.08, 2.08)          # HeadYaw (URDF ±2,0857)
        self.pitch_lim = (-0.70, 0.63)        # HeadPitch (URDF −0,7068 … 0,6371)
        self.tfb = Buffer()
        TransformListener(self.tfb, self)
        self.lock = threading.Lock()
        self.cloud = None
        self.js = {}
        self.target = ""
        self.create_subscription(PointCloud2, self.cloud_topic, self._cloud, 2)
        self.create_subscription(JointState, "/pepper/joint_states", self._js, 20)
        self.create_subscription(String, "/sam/objetivo", lambda m: setattr(self, "target", m.data.strip()), 2)
        self.pub = self.create_publisher(String, "/sam/objetos", 5)
        self.mpub = self.create_publisher(MarkerArray, "/sam/objetos_markers", 5)
        self.head = ActionClient(self, FollowJointTrajectory, "/pepper/Head_controller/follow_joint_trajectory")
        self.head_busy_until = 0.0
        self.sweep_i = 0
        self.last_stamp = None
        self.track = None            # (clase pedida, xy del último objetivo): seguimiento si cambia la clase vista
        self.create_timer(self.period, self._tick)
        self.get_logger().info(f"detector sobre {self.cloud_topic}, mirada {'sí' if self.gaze else 'no'}")

    def _cloud(self, m):
        with self.lock:
            self.cloud = m

    def _js(self, m):
        self.js.update(zip(m.name, m.position))

    def _tf(self, target, source, stamp):
        t = self.tfb.lookup_transform(target, source, stamp, timeout=rclpy.duration.Duration(seconds=0.2))
        R = quat_mat(t.transform.rotation)
        tr = t.transform.translation
        return R, np.array([tr.x, tr.y, tr.z])

    def _points(self, m):
        H, W = m.height, m.width
        a = np.frombuffer(bytes(m.data), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
        a = a.reshape(H, W)[::self.stride, ::self.stride].reshape(-1)
        P = np.stack([a["x"], a["y"], a["z"]], 1)
        return P[np.isfinite(P).all(1)]

    def _tick(self):
        with self.lock:
            m = self.cloud
        if m is None or m.header.stamp == self.last_stamp:
            return
        self.last_stamp = m.header.stamp
        stamp = Time.from_msg(m.header.stamp)
        try:
            R, t = self._tf("base_footprint", m.header.frame_id, stamp)
            parts = []
            for a, b, r in ROBOT_PARTS:
                _, pa = self._tf("base_footprint", a, stamp)
                _, pb = self._tf("base_footprint", b, stamp)
                parts.append((pa, pb, r))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"TF: {e}", throttle_duration_sec=5)
            return
        B = self._points(m) @ R.T + t
        keep = np.ones(len(B), bool)
        for pa, pb, r in parts:
            keep &= seg_dist(B, pa, pb) > r
        B = B[keep]
        surf, objs = PC.detect(B)
        # posición de cada objeto en la imagen (ángulos respecto del eje óptico): para la mirada y «estable»
        for o in objs:
            # se apunta al CENTRO del objeto (no al punto de agarre, que en una botella es la tapa: al centrar la tapa
            # la cabeza sube a −40°, deja de ver el resto y la botella pasaba a «botella_acostada»)
            c = R.T @ (np.array(o["center"]) - t)
            o["ang_img_deg"] = [math.degrees(math.atan2(c[0], c[2])), math.degrees(math.atan2(c[1], c[2]))]
        tgt = self._pick_target(objs)
        moving = time.time() < self.head_busy_until
        estable = False
        if tgt is not None and not moving:
            err = math.hypot(*[math.radians(v) for v in tgt["ang_img_deg"]])
            at_lim = (min(abs(self.js.get("HeadPitch", 0) - l) for l in self.pitch_lim) < 0.02 or
                      min(abs(self.js.get("HeadYaw", 0) - l) for l in self.yaw_lim) < 0.02)
            estable = err < self.center_tol or (at_lim and err < self.edge_tol)
        msg = {"stamp": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, "estable": estable,
               "objetivo": objs.index(tgt) if tgt is not None else None, "objetivo_pedido": self.target,
               "superficie": None if surf is None else {"top": surf["top"], "center": surf["center"].tolist(),
                                                        "size": surf["size"].tolist(), "yaw": surf["yaw"]},
               "objetos": objs}
        self.pub.publish(String(data=json.dumps(msg)))
        self._markers(objs, m.header.stamp, tgt)
        if self.gaze and not moving:
            self._look(tgt)

    def _pick_target(self, objs):
        objs = [o for o in objs if math.hypot(o["grasp"][0], o["grasp"][1]) <= self.target_range]
        if not objs:
            return None
        if self.target:
            c = [o for o in objs if o["kind"] == self.target]
            if not c and self.track and self.track[0] == self.target:
                # la clase vista cambió (objeto visto en parte): el objeto a < 5 cm del último objetivo sigue siéndolo
                near = min(objs, key=lambda o: math.dist(o["center"][:2], self.track[1]))
                if math.dist(near["center"][:2], self.track[1]) < 0.05:
                    near["kind_visto"], near["kind"] = near["kind"], self.target
                    c = [near]
            if not c:
                return None
            objs = c
        tgt = min(objs, key=lambda o: math.hypot(o["grasp"][0], o["grasp"][1]))
        self.track = (self.target, tgt["center"][:2])
        return tgt

    def _look(self, tgt):
        if "HeadYaw" not in self.js:
            return
        yaw, pitch = self.js["HeadYaw"], self.js["HeadPitch"]
        if tgt is None:
            # barrido en dos filas: a la altura de head_pitch y mirando más arriba (la cámara de cerca va inclinada
            # 0,5 rad hacia abajo: sobre la barra, la parte de arriba de una botella de pie queda fuera de la imagen)
            seq = [(y, p_) for p_ in (self.pitch0, self.pitch0 - 0.4) for y in (0.0, self.sweep_yaw, -self.sweep_yaw)]
            goal = seq[self.sweep_i % len(seq)]
            self.sweep_i += 1
        else:
            ex, ey = (math.radians(v) for v in tgt["ang_img_deg"])
            if math.hypot(ex, ey) < self.center_tol * 0.5:
                return
            # x de la imagen a la derecha → HeadYaw negativo; y hacia abajo → HeadPitch positivo (mira abajo)
            goal = (max(self.yaw_lim[0], min(self.yaw_lim[1], yaw - ex)),
                    max(self.pitch_lim[0], min(self.pitch_lim[1], pitch + ey)))
            if abs(goal[0] - yaw) < 0.005 and abs(goal[1] - pitch) < 0.005:
                return   # en el tope: no hay nada más que mover
        dt = max(0.6, 1.2 * max(abs(goal[0] - yaw), abs(goal[1] - pitch)))
        tr = JointTrajectory(joint_names=["HeadYaw", "HeadPitch"], points=[JointTrajectoryPoint(
            positions=[float(goal[0]), float(goal[1])], time_from_start=Duration(sec=int(dt), nanosec=int(dt % 1 * 1e9)))])
        if self.head.server_is_ready():
            self.head.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))
            # tiempo de simulación ≈ más lento que el real: margen generoso antes de volver a medir
            self.head_busy_until = time.time() + 2.5 * dt + 1.0

    def _markers(self, objs, stamp, tgt):
        ma = MarkerArray()
        ma.markers.append(Marker(action=Marker.DELETEALL))
        for i, o in enumerate(objs):
            mk = Marker(type=Marker.CUBE, id=i, action=Marker.ADD, ns="objetos")
            mk.header.frame_id, mk.header.stamp = "base_footprint", stamp
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = o["center"]
            mk.pose.orientation.z, mk.pose.orientation.w = math.sin(o["yaw"] / 2), math.cos(o["yaw"] / 2)
            mk.scale.x, mk.scale.y, mk.scale.z = (max(v, 0.005) for v in o["size"])
            r, g, b = COLORS.get(o["kind"], (0.6, 0.6, 0.6))
            mk.color = ColorRGBA(r=r, g=g, b=b, a=0.9 if o is tgt else 0.5)
            ma.markers.append(mk)
            tx = Marker(type=Marker.TEXT_VIEW_FACING, id=100 + i, action=Marker.ADD, ns="clases",
                        text="\n".join(LABEL_PT.get(o["kind"], o["kind"]).split()))
            tx.header = mk.header
            tx.pose.position = Point(x=o["center"][0], y=o["center"][1], z=o["center"][2] + o["size"][2] / 2 + 0.04)
            tx.scale.z = 0.03
            tx.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            ma.markers.append(tx)
        self.mpub.publish(ma)


def main():
    rclpy.init()
    n = Detector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
