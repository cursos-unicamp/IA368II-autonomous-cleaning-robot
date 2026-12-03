"""visitor_approach de la Fase 3 (pepper_visitors) adaptado a SAM en CoppeliaSim.

    ros2 run sam_coppelia visitor_approach            # envoltorio: entorno de yolo_ros (GPU)
    ros2 topic pub --once /pepper/visitor_call std_msgs/String "data: hola"

Es el mismo comportamiento (buscar con la cabeza y girando la base, quedarse con la persona quieta
más cercana, ir con Nav2 a 1 m, ponerse de frente y seguirla con la cabeza, fin de la charla por
/pepper/visitor_done o silencio). Lo que cambia respecto a Pepper en Gazebo:

  - Cámara: /sam/camera/image_raw (RGB 320×240, 70° de campo, sin camera_info ni TF).
  - SAM NO tiene cámara de profundidad: la posición de la persona sale del LÁSER. La columna del
    centro de la caja de YOLO da el rumbo (rumbo de la cámara = HeadYaw real, /pepper/joints/HeadYaw);
    en ese sector del /sam/scan se toma el grupo de ecos más cercano (las piernas).
  - Cabeza: std_msgs/Float32 en /pepper/head/yaw y /pepper/head/pitch (script de la cámara del
    profesor; la cabeza sigue la orden con un filtro de primer orden de ~0.5 s).
  - Base: /sam/cmd_vel (remapeado en el launch) para ponerse de frente.
  - Puntos de observación (`vantage_points`): si tras buscar (delante y detrás) no hay nadie quieto, va al
    punto más cercano y busca otra vez. El láser está a 0.22 m: desde el oeste del comedor la barra de la cocina
    (0.98 m) tapa las piernas de quien está en la cocina, el láser da el punto de la barra y la persona se
    descarta (`on_map`). Desde la entrada de la cocina (3.1, 1.1) se la ve (2026-11-30).
  - Personaje elegido en la app (selector «Hablo como…»): la llamada llega como JSON
    {"text", "persona": {"name", "pos": [x, y], "call_from": [x, y, rumbo°]}} (config/house.yaml). SAM va a
    `call_from`, busca con la cámara y sólo se acerca a una persona detectada a < `persona_radius` de `pos`; ahí
    no descarta los ecos pegados a un mueble (la persona sentada en el sillón). Sin personaje, como siempre.
  - Sin clasificador de aspecto (visitor_cls.pt se entrenó con las personas de Gazebo; en la casa hay
    "Bills"): no describe la ropa al saludar ni descarta a nadie por el aspecto.
"""
import json
import math
import threading

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

from pepper_visitors import visitor_approach as base

from .pt import pt

CAM_HFOV = math.radians(70.0)   # SAM_Face_Tracking_Camera: perspective angle 1.2217 rad, 320×240
CAM_W = 320
FX = (CAM_W / 2) / math.tan(CAM_HFOV / 2)


class SamVisitorApproach(base.VisitorApproach):
    def __init__(self):
        super().__init__()
        # La "profundidad" de SAM es su láser: observe() de la base sólo pide que self.depth no sea None
        self.scan_lock = threading.Lock()
        self.head_yaw = 0.0
        self.create_subscription(LaserScan, "/sam/scan", self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, "/pepper/joints/HeadYaw", self._yaw_cb, 10)
        self.pub_yaw = self.create_publisher(Float32, "/pepper/head/yaw", 10)
        self.pub_pitch = self.create_publisher(Float32, "/pepper/head/pitch", 10)
        self.cls = None
        self.settle = max(self.settle, 1.5)
        vp = list(self.declare_parameter("vantage_points", [0.0]).value)     # [x, y, rumbo°, ...]
        self.vantage = [(vp[i], vp[i + 1], math.radians(vp[i + 2])) for i in range(0, len(vp) - 2, 3)]
        self.vantage_min = self.declare_parameter("vantage_min_dist", 1.0).value
        self._cand_calls = 0
        self.persona = None
        self.persona_radius = self.declare_parameter("persona_radius", 1.0).value

    # ---------- personaje elegido en la app ----------
    def _handle_call(self, text):
        self.persona = None
        if text.lstrip().startswith("{"):
            try:
                d = json.loads(text)
                text, self.persona = str(d.get("text", "")), d.get("persona") or None
            except ValueError:
                pass
        try:
            return super()._handle_call(text)
        finally:
            self.persona = None

    # ---------- SAM fala português (pt.py): também o que diz a base de pepper_visitors ----------
    def say(self, text):
        super().say(pt(text))

    def status(self, phase, text="", **extra):
        super().status(phase, pt(text), **extra)

    def on_map_obstacle(self, x, y):
        # con personaje: junto a su sitio no se descartan los ecos pegados a un mueble (piernas contra el sillón)
        if self.persona and math.dist((x, y), self.persona["pos"]) < self.persona_radius:
            return False
        return super().on_map_obstacle(x, y)

    def _behave(self, text, log):
        self._cand_calls = 0
        self._log = log
        p = self.persona
        if p:
            log["persona"] = p
            if not self.leave_dock(text, log):
                return
            x, y, yaw = p["call_from"]
            self.get_logger().info(f"Me llama {p['name']}: voy a ({x:.2f}, {y:.2f}) para verla")
            self.status("searching", f"Vou até {p.get('label', p['name'])}.", call=text)
            self.say("Sim? Já vou.")
            self.head(0.0, self.head_pitch)
            log["call_from_nav_ok"] = bool(self.go_to(x, y, math.radians(yaw)))
            if p.get("no_detect"):
                return self._talk_without_detection(p, log)
        return super()._behave(text, log)

    def _talk_without_detection(self, p, log):
        """Personaje que la percepción no ve (echada en la cama): ya en `call_from`, de frente a `pos` y a conversar,
        como al final de una aproximación normal (estado `reached`)."""
        from geometry_msgs.msg import PointStamped
        import time
        tgt = (float(p["pos"][0]), float(p["pos"][1]))
        self.target = tgt
        self.pub_target.publish(PointStamped(header=self._hdr(), point=self._pt(tgt)))
        self.status("facing", "Fico de frente.", target=list(tgt))
        log["facing_error"] = self.face(tgt)
        end = self.robot_pose()
        log["robot_end"] = end
        d = math.dist(end[:2], tgt) if end else 0.0
        log.update(final_dist=d, no_detect=True, result="reached" if log.get("call_from_nav_ok") else "nav_failed")
        if not log.get("call_from_nav_ok"):
            self.say("Desculpe, não consigo chegar até você.")
            self.status("nav_failed", "O Nav2 não encontrou como chegar.", target=list(tgt))
            return
        self.say("Olá, em que posso ajudar?")
        self.talking, self.t_talk = True, time.monotonic()
        self.status("reached", f"A {d:.2f} m, de frente.", target=list(tgt), dist=round(d, 2))

    def _candidates(self, people, robot):
        """Como la base; la 2.ª vez (después de mirar atrás) sin nadie quieto → punto de observación y otra búsqueda."""
        out = super()._candidates(people, robot)
        self._cand_calls += 1
        if self.persona:          # sólo la persona elegida (ya fue a un sitio desde donde se la ve)
            return [c for c in out if math.dist(c["pos"], self.persona["pos"]) < self.persona_radius]
        if out or self._cand_calls != 2 or not self.vantage:
            return out
        far = [v for v in self.vantage if math.dist(v[:2], robot[:2]) > self.vantage_min]
        if not far:
            return out
        # con el rumbo del lugar (config/places.yaml): llegando con el de la marcha, desde el oeste del comedor SAM
        # quedaba mirando al este y no veía la cocina (corrida 11, 2026-11-30)
        vx, vy, yaw = min(far, key=lambda v: math.dist(v[:2], robot[:2]))
        self.get_logger().info(f"Nadie quieto a la vista: voy al punto de observación ({vx:.2f}, {vy:.2f})")
        self.status("searching", "Não te vejo daqui: vou dar uma olhada.")
        self.say("Não te vejo daqui, vou dar uma olhada.")
        self.head(0.0, self.head_pitch)
        self._log["vantage"] = {"from": list(robot[:2]), "to": [vx, vy], "nav_ok": bool(self.go_to(vx, vy, yaw))}
        new_robot = self.robot_pose() or robot
        new = self.search(self.head_yaws)
        if not super()._candidates(new, new_robot):        # como la búsqueda normal: también detrás
            self.head(0.0, self.head_pitch)
            self.spin_base(math.pi)
            new += [p for p in self.search(self.back_yaws) if not any(math.dist(p["pos"], q["pos"]) < 0.6 for q in new)]
        people.extend(p for p in new if not any(math.dist(p["pos"], q["pos"]) < 0.6 for q in people))
        out = super()._candidates(new, new_robot)
        self._log["vantage"]["people"] = len(new)
        self._log["vantage"]["candidates"] = len(out)
        return out

    def _scan_cb(self, msg):
        with self.lock:
            self.depth = msg

    def _yaw_cb(self, msg):
        self.head_yaw = msg.data

    def head(self, yaw, pitch, t=0.8):
        self.pub_yaw.publish(Float32(data=float(np.clip(yaw, -2.0, 2.0))))
        self.pub_pitch.publish(Float32(data=float(np.clip(pitch, -0.7, 0.5))))

    def locate(self, box, rgb_msg, scan):
        """Posición (x, y) en map de la persona de la caja `box`: rumbo por la cámara, distancia por el
        láser (el grupo de ecos más cercano dentro del sector de la caja)."""
        x1, _, x2, _ = box
        # 1) la cámara elige el grupo de ecos: el punto más cercano del sector central de la caja
        #    (el rumbo de la cámara tiene unos grados de error: la cámara no está sobre el eje de HeadYaw)
        cu = (x1 + x2) / 2
        half = max(0.35 * (x2 - x1), 4.0)
        a_lo = self.head_yaw + math.atan((CAM_W / 2 - (cu + half)) / FX)
        a_hi = self.head_yaw + math.atan((CAM_W / 2 - (cu - half)) / FX)
        T = self.lookup(self.map_frame, scan.header.frame_id, Time())
        if T is None:
            return None
        r = np.asarray(scan.ranges, np.float32)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min)
        sel = ok & (a >= a_lo) & (a <= a_hi)
        if sel.sum() < 2:
            return None
        k0 = np.flatnonzero(sel)[np.argmin(r[sel])]
        # 2) la posición sale sólo del láser: centro de todos los ecos a < 0.3 m de ese punto (las dos
        #    piernas), empujado 5 cm hacia atrás (el láser ve la cara delantera de las piernas)
        xs, ys = r * np.cos(a), r * np.sin(a)
        clus = ok & (np.hypot(xs - xs[k0], ys - ys[k0]) < 0.3)
        cx, cy = float(xs[clus].mean()), float(ys[clus].mean())
        d = math.hypot(cx, cy)
        cx, cy = cx * (d + 0.05) / d, cy * (d + 0.05) / d
        p = T @ np.array([cx, cy, 0.0, 1.0])
        return float(p[0]), float(p[1])


def main():
    rclpy.init()
    node = SamVisitorApproach()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
