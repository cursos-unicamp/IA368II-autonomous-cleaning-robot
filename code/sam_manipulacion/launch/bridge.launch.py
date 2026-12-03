"""Puente CoppeliaSim ↔ ROS 2 + robot_state_publisher con el URDF de SAM.

    # CoppeliaSim 4.10 abierto CON interfaz y la escena con SAM cargada (sin Play: el puente la arranca paso a paso)
    ros2 launch sam_manipulacion bridge.launch.py              # port:=23000 real_time_factor:=0.0
    ros2 launch sam_manipulacion bridge.launch.py casa:=true   # en house_manip.ttt (CoppeliaSim abierto con ROS 2)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("sam_manipulacion")
    urdf = open(os.path.join(share, "urdf", "sam.urdf")).read()
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="23000"),
        DeclareLaunchArgument("real_time_factor", default_value="0.0"),
        # casa:=true → escena house_manip.ttt: la TF odom → base_footprint la publica sam_ros2.lua de Kevin
        DeclareLaunchArgument("casa", default_value="false"),
        # camaras:=depth_cerca:5 → sólo la de la cabeza a 5 Hz (pick); vacío = todas (config/cameras.yaml)
        DeclareLaunchArgument("camaras", default_value=""),
        Node(package="sam_manipulacion", executable="sam_bridge", output="screen",
             parameters=[{"port": LaunchConfiguration("port"),
                          "real_time_factor": LaunchConfiguration("real_time_factor"),
                          "camaras": LaunchConfiguration("camaras"),
                          "publish_odom_tf": PythonExpression(["'", LaunchConfiguration("casa"), "' != 'true'"])}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf, "use_sim_time": True}],
             remappings=[("joint_states", "/pepper/joint_states")]),
    ])
