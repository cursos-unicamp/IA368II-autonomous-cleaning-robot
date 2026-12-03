"""SLAM de la casa con el láser de SAM (CoppeliaSim ya abierto y en Play).

    ros2 launch sam_coppelia slam.launch.py                   # SLAM + RViz, SAM se mueve a mano
    ros2 launch sam_coppelia slam.launch.py route:=mapping    # además recorre la ruta de mapeo
    ros2 launch sam_coppelia slam.launch.py rviz:=false out:=/ruta/exp   # + trayectoria en CSV

Reutiliza pepper_multilaser_slam/launch/slam.launch.py (slam_toolbox lifecycle con el yaml del V9)
con /sam/scan, 5 m y los ajustes de config/slam_sam.yaml. Incluye el clock_relay (/clock).
Guardar el mapa al final:
    ros2 run nav2_map_server map_saver_cli -f sam_coppelia/maps/house --ros-args -p use_sim_time:=true
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def make(context):
    share = FindPackageShare("sam_coppelia").perform(context)
    slam_share = FindPackageShare("pepper_multilaser_slam").perform(context)
    actions = [
        Node(package="sam_coppelia", executable="clock_relay", output="screen"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "slam.launch.py")),
            launch_arguments={"scan": "/sam/scan", "max_laser_range": "5.0",
                              "overrides": os.path.join(share, "config", "slam_sam.yaml")}.items()),
    ]
    if LaunchConfiguration("rviz").perform(context) == "true":
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "sam.rviz")],
                            parameters=[{"use_sim_time": True}]))
    route = LaunchConfiguration("route").perform(context)
    if route:
        actions.append(Node(package="sam_coppelia", executable="route_driver", output="screen",
                            parameters=[{"route": route, "use_sim_time": True}]))
    out = LaunchConfiguration("out").perform(context)
    if out:
        os.makedirs(out, exist_ok=True)
        actions.append(Node(package="pepper_multilaser_slam", executable="trajectory_recorder",
                            output="log", remappings=[("/pepper/odom_groundtruth", "/sam/odom_groundtruth")],
                            parameters=[{"output": os.path.join(out, "trajectory.csv"), "use_sim_time": True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("route", default_value="", description="ruta de config/house.yaml (vacío = no)"),
        DeclareLaunchArgument("out", default_value="", description="carpeta para trajectory.csv (vacío = no)"),
        OpaqueFunction(function=make),
    ])
