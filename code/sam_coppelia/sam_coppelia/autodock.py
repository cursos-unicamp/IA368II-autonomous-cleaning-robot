"""autodock de la Fase 4 (pepper_cleaning) para SAM: misma máquina de estados (TO_PREDOCK → SEEK →
APPROACH → LOST → CHARGING → UNDOCK), con los plazos en tiempo de simulación (sim_time.py) y la base de
config/dock.yaml de este paquete. En el launch: /pepper/cmd_vel → /sam/cmd_vel.
"""
import os

import rclpy
from ament_index_python.packages import get_package_share_directory

import pepper_cleaning.autodock as base
from pepper_cleaning.common import load_dock

from .pt import pt
from .sim_time import use_sim_clock

DOCK = os.path.join(get_package_share_directory("sam_coppelia"), "config", "dock.yaml")
base.load_dock = lambda path="": load_dock(path or DOCK)


class SamAutoDock(base.AutoDock):
    """Lo mismo, hablando en portugués (pt.py)."""

    def set_state(self, state, say=""):
        super().set_state(state, pt(say))


def main():
    rclpy.init()
    node = SamAutoDock()
    use_sim_clock(base, node)
    node.t_state = node.t_signal = 0.0
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
