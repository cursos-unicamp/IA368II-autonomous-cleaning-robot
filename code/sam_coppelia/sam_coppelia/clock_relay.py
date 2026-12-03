"""Publica /clock con el tiempo de la simulación de CoppeliaSim.

El plugin simROS2 de CoppeliaSim 4.10 no trae rosgraph_msgs/Clock, así que el script de SAM
(coppelia/sam_ros2.lua) sella /sam/odom con el tiempo de la simulación y este nodo lo reenvía como
/clock. Con eso los demás nodos pueden usar use_sim_time:=true. Corre él mismo con el reloj del
sistema (no puede depender de /clock).
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockRelay(Node):
    def __init__(self):
        super().__init__("clock_relay")
        topic = self.declare_parameter("source", "/sam/odom").value
        self.pub = self.create_publisher(Clock, "/clock", QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.last = None
        self.create_subscription(Odometry, topic, self.on_odom, 10)
        self.get_logger().info(f"/clock <- sello de {topic}")

    def on_odom(self, msg):
        t = msg.header.stamp
        key = (t.sec, t.nanosec)
        if self.last is not None and key < self.last:
            self.get_logger().warn("el tiempo de la simulación retrocedió (¿se reinició la simulación?)")
        self.last = key
        self.pub.publish(Clock(clock=t))


def main():
    rclpy.init()
    node = ClockRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
