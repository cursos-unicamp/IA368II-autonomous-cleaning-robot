"""Nav2 para SAM en la casa (CoppeliaSim ya abierto y en Play).

    ros2 launch sam_coppelia nav.launch.py                    # AMCL + Nav2 + RViz con maps/house.yaml
    ros2 launch sam_coppelia nav.launch.py rviz:=false places:=false

El mapa está en el frame world de CoppeliaSim (tools/map_to_world.py), así que las coordenadas de
config/house.yaml (lugares, personas, salida del robot) valen tal cual en `map`. AMCL arranca en la
salida del robot (config/nav2_sam.yaml, initial_pose). Incluye el clock_relay (/clock) y el
place_navigator ("ve a la cocina") con los lugares de config/places.yaml.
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
    bringup = FindPackageShare("nav2_bringup").perform(context)
    actions = [
        Node(package="sam_coppelia", executable="clock_relay", output="screen"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "bringup_launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map").perform(context),
                "params_file": os.path.join(share, "config", "nav2_sam.yaml"),
                "use_sim_time": "true",
                "autostart": "true",
                "use_composition": "False",
            }.items()),
    ]
    if LaunchConfiguration("rviz").perform(context) == "true":
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "sam.rviz")],
                            parameters=[{"use_sim_time": True}]))
    if LaunchConfiguration("places").perform(context) == "true":
        # el de la Fase 3 (pepper_visitors), con los lugares de la casa; envoltorio de sam_coppelia: etiquetas de
        # RViz en portugués (2026-12-02)
        actions.append(Node(package="sam_coppelia", executable="place_navigator", output="screen",
                            parameters=[{"use_sim_time": True,
                                         "places_file": os.path.join(share, "config", "places.yaml")}]))
    return actions


def generate_launch_description():
    default_map = os.path.join(FindPackageShare("sam_coppelia").find("sam_coppelia"), "maps", "house.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=default_map),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("places", default_value="true"),
        OpaqueFunction(function=make),
    ])
