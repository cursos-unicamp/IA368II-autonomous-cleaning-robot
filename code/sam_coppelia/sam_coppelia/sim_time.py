"""Reloj de la simulación para los nodos de pepper_cleaning.

autodock y cleaner miden sus plazos (tiempo límite de un tramo de Nav2, duración del giro de búsqueda,
retroceso al salir de la base, señal perdida) con time.monotonic(), el reloj de pared. En Gazebo daba
igual (RTF ~1), pero CoppeliaSim con la casa va a ~0.45× del tiempo real: los tramos caducaban antes de
que SAM pudiera recorrerlos y el retroceso de la base salía de la mitad. use_sim_clock(módulo, nodo)
cambia el `time` de ese módulo por uno cuyo monotonic() es el reloj ROS del nodo (/clock, use_sim_time).
"""
import time as _time


class _SimTime:
    def __init__(self, node):
        self.node = node

    def monotonic(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def __getattr__(self, name):          # time.sleep, time.time... los de siempre
        return getattr(_time, name)


def use_sim_clock(module, node):
    module.time = _SimTime(node)
