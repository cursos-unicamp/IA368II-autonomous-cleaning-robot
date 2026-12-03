"""El puente de Ervin (sam_manipulacion.bridge) para la casa, que suelta el modo paso a paso al cerrarse.

En la casa corre con stop_on_exit false (cerrar el puente no debe detener la casa). Pero el puente pone a
CoppeliaSim en modo paso a paso (sim.setStepping) y, con stop_on_exit false, al salir no lo deshace: CoppeliaSim se
queda esperando el step() de un cliente que ya no existe y la casa entera queda congelada (visto el 2026-11-28 al
reiniciar la pila: estado «corriendo», tiempo detenido). Aquí, al cerrarse (Ctrl+C / SIGINT del launch), el mismo
cliente ZMQ llama sim.setStepping(False). Con SIGKILL no hay remedio: detener y volver a dar Play.
"""
import rclpy
from rclpy.executors import MultiThreadedExecutor

from sam_manipulacion.bridge import SamBridge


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
        try:
            node.sim.setStepping(False)
            print("[house_bridge] modo paso a paso desactivado", flush=True)
        except Exception as e:  # noqa: BLE001
            print(f"[house_bridge] no pude desactivar el modo paso a paso: {e!r}", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
