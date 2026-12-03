"""dirt_floor de la Fase 4 (pepper_cleaning) en la casa de CoppeliaSim.

    ros2 run sam_coppelia dirt_floor --ros-args -r /pepper/odom_groundtruth:=/sam/odom_groundtruth

Es el mismo nodo (baldosas sucias sobre las celdas libres del mapa en las zonas de config/dirt.yaml; se
limpian cuando el cepillo, /pepper/brush, pasa a menos de `brush_radius` del centro del robot según el
ground truth; publica /pepper/dirt/status, /grid y /tiles, y /pepper/dirt/reset ensucia de nuevo). Lo
que cambia:

  - Las personas quietas que se excluyen salen de config/house.yaml (no de un mundo de Gazebo).
  - La base de carga, de config/dock.yaml de este paquete (map = world, sin desplazamiento).
  - El dibujo: en vez de crear mallas en Gazebo, publica las baldosas sucias en /sam/dirt/tiles_xy
    (std_msgs/String "tile x1 y1 x2 y2 ...", frame world) y el script coppelia/dirt_view.lua de la
    escena arma con ellas una malla marrón 3 mm sobre el piso. Se publica al cambiar y cada 3 s (simROS2
    no tiene QoS latched: así la escena se pone al día si arranca después).
"""
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

import pepper_cleaning.dirt_floor as base
from pepper_cleaning.common import load_dock

SHARE = get_package_share_directory("sam_coppelia")
DOCK = os.path.join(SHARE, "config", "dock.yaml")
HOUSE = os.path.join(SHARE, "config", "house.yaml")


def house_people(_world=None):
    with open(HOUSE) as f:
        cfg = yaml.safe_load(f)
    return [(p["x"], p["y"]) for p in cfg.get("people_static", [])]


class _NoGazebo:
    def request(self, *args, **kwargs):
        return False, None


# el nodo base llama a estos nombres de su módulo al construirse
base.load_dock = lambda path="": load_dock(path or DOCK)
base.static_people = house_people
base.GzNode = _NoGazebo


class SamDirtFloor(base.DirtFloor):
    def __init__(self):
        super().__init__()
        self.pub_xy = self.create_publisher(String, "/sam/dirt/tiles_xy", 10)
        self.last_xy = None
        self.ticks = 0

    def _spawn_once(self):
        if not self.spawned:
            self.spawned = True
            self.refresh()
            self.get_logger().info("piso sucio: publicando /sam/dirt/tiles_xy para coppelia/dirt_view.lua")

    def refresh(self):
        if not self.spawned:
            return
        with self.lock:
            self.changed = set()
            xy = " ".join(f"{t['x']:.3f} {t['y']:.3f}" for t in self.tiles.values() if t["dirty"])
        self.ticks += 1
        if xy != self.last_xy or self.ticks % 3 == 0:
            self.last_xy = xy
            self.pub_xy.publish(String(data=f"{self.tile} {xy}".strip()))


def main():
    rclpy.init()
    node = SamDirtFloor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
