"""cleaner de la Fase 4 (pepper_cleaning) en la casa: limpieza por cobertura con Nav2.

    ros2 run sam_coppelia cleaner --ros-args -p config:=.../dirt.yaml -p map:=.../house.yaml

Mismo nodo (zigzag por zonas con NavigateThroughPoses, cortes con el mapa y el costmap, repaso de lo no
cubierto según AMCL, pausa para cargar y para atender visitantes; órdenes en /pepper/clean_cmd). Cambia
que la base de carga sale de config/dock.yaml de este paquete, que habla en portugués (pt.py) y que el tiempo
límite de cada tramo se mide en tiempo de simulación (sim_time.py: la casa va a ~0.45× del tiempo real).
"""
import os

import rclpy
from ament_index_python.packages import get_package_share_directory

import pepper_cleaning.cleaner as base
from pepper_cleaning.common import load_dock

from .pt import pt
from .sim_time import use_sim_clock

DOCK = os.path.join(get_package_share_directory("sam_coppelia"), "config", "dock.yaml")
base.load_dock = lambda path="": load_dock(path or DOCK)


FETCH_ACTIVE = ("going", "looking", "approaching", "reaching", "grasping", "holding", "delivering", "offering")


class SamCleaner(base.Cleaner):
    """+ un solo dueño del robot con sam_fetch: mientras SAM trae un objeto la limpieza queda en pausa
    (PAUSED_VISITOR, como con un visitante) y sigue cuando el pedido termina. El bridge publica /pepper/fetch
    ANTES de /pepper/visitor_done; por eso el pedido se marca al recibir /pepper/fetch y el `done` del visitante no
    retoma la limpieza en medio del pedido. "la cocina" = zona `comedor` (intents.ZONE_WORDS)."""

    def __init__(self):
        super().__init__()
        self.fetching = False
        self.create_subscription(base.String, "/pepper/fetch", self._fetch_req_cb, 10)
        self.create_subscription(base.String, "/pepper/fetch_status", self._fetch_status_cb, 10)

    def say(self, text):
        super().say(pt(text))                      # SAM fala português (pt.py)

    def publish_status(self):
        text, self.text = self.text, pt(self.text)
        try:
            super().publish_status()
        finally:
            self.text = text

    def resolve(self, text):
        z = super().resolve(text)
        if z is None:
            from .intents import _zone, norm
            z = _zone(norm(text))
            z = z if z in self.zones else None
        return z

    def _pause_for_fetch(self):
        if self.state == "CLEANING":
            self.cancel_nav()
            self.brush(False)
            self.set_speed(0.0)
            self.state = "PAUSED_VISITOR"
            self.text = "Estou trazendo algo que me pediram."
            self.get_logger().info(f"pausa por un pedido en {self.zone}, tramo {self.seg}")

    def _fetch_req_cb(self, msg):
        words = base.norm(msg.data.replace('"', " ")).split()
        if any(w in words for w in ("gracias", "dame", "damela", "toma", "tomo", "soltar", "suelta", "obrigado",
                                   "obrigada", "solta", "solte", "pego", "peguei")) and \
                "object" not in msg.data:
            return      # "la tomo" mientras ofrece: no es un pedido nuevo
        self.fetching = True
        self._pause_for_fetch()

    def _fetch_status_cb(self, msg):
        try:
            phase = base.json.loads(msg.data).get("phase", "")
        except ValueError:
            return
        if phase in FETCH_ACTIVE:
            self.fetching = True
            self._pause_for_fetch()
        elif phase == "busy":
            return
        elif self.fetching:
            self.fetching = False
            if self.state == "PAUSED_VISITOR" and not self.visitor:
                self.resume()

    def resume(self):
        if self.fetching:          # el visitante terminó porque SAM va por un objeto: seguir en pausa
            self.state = "PAUSED_VISITOR"
            return
        super().resume()


def main():
    rclpy.init()
    node = SamCleaner()
    use_sim_clock(base, node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.brush(False)
        node.destroy_node()
        rclpy.try_shutdown()
