"""Detector de objetos de Ervin (sam_manipulacion.detector) para la casa: apagado salvo cuando SAM manipula.

    ros2 run sam_coppelia detector_gate --ros-args -p use_sim_time:=true -p head_pitch:=0.4

Sin tocar el nodo de Ervin (subclase):

1. Encendido/apagado: `/sam/detector_enable` (std_msgs/Bool, latched). Apagado no procesa la nube ni mueve la cabeza.
   En los bancos de Ervin el detector siempre corre; en la casa, su barrido de la cabeza peleaba con visitor_approach,
   la app y la navegación. Lo enciende sam_fetch al llegar al mueble y lo apaga al terminar.

2. Cabeza: va por /pepper/Head_controller del puente de Ervin, como en sus bancos. El script de la cámara de SAM
   (build_scene.py, patch_camera) sólo mueve la cabeza 3 s después de una orden en /pepper/head/yaw|pitch
   (visitor_approach, la app); fuera de eso no la toca. (La primera versión mandaba la cabeza por un relevo a
   /pepper/head/*, cuando el script la pisaba en cada paso; ya no hace falta.)
"""

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from sam_manipulacion.detector import Detector


class GatedDetector(Detector):
    def __init__(self):
        super().__init__()
        self.enabled = bool(self.declare_parameter("enabled", False).value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/sam/detector_enable", self._enable, latched)
        self.get_logger().info(f"detector de la casa: {'encendido' if self.enabled else 'apagado'} hasta "
                               "/sam/detector_enable; cabeza por /pepper/Head_controller")

    def _enable(self, m):
        if bool(m.data) != self.enabled:
            self.get_logger().info("detector " + ("encendido" if m.data else "apagado"))
        self.enabled = bool(m.data)
        if self.enabled:
            self.sweep_i = 0
            self.track = None

    def _tick(self):
        if self.enabled:
            super()._tick()


def main():
    rclpy.init()
    n = GatedDetector()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
