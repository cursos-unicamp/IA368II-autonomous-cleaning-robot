"""Limpieza de la casa + base de carga (tarea 6). CoppeliaSim abierto y en Play con
scenes/scene_house_sam.ttt (que ya trae la base de carga y el script dirt_view del piso sucio).

    ros2 launch sam_coppelia cleaning.launch.py
    ros2 launch sam_coppelia cleaning.launch.py visitors:=true battery:=40.0 rviz:=false

Incluye nav.launch.py (AMCL + Nav2 + lugares) o, con visitors:=true, visitors.launch.py (+ atender
llamadas mientras limpia, tarea 7), y los nodos de la Fase 4 (pepper_cleaning) adaptados a SAM:
  - dock_station, battery_sim: los mismos, con config/dock.yaml de este paquete (map = world) y los
    tópicos de SAM (/sam/odom_groundtruth);
  - autodock (sam_coppelia): el mismo, con sus plazos en tiempo de simulación y /sam/cmd_vel;
  - dirt_floor (sam_coppelia): baldosas de config/dirt.yaml sobre maps/house; las dibuja dirt_view.lua;
  - cleaner (sam_coppelia): zigzag por zonas con Nav2, pausa para cargar.

Órdenes:
    ros2 topic pub -w 1 --once /pepper/clean_cmd std_msgs/String "data: start"            # toda la casa
    ros2 topic pub -w 1 --once /pepper/clean_cmd std_msgs/String "data: start la sala"
    ros2 topic pub -w 1 --once /pepper/clean_cmd std_msgs/String "data: stop"
    ros2 topic pub -w 1 --once /pepper/dirt/reset std_msgs/Empty "{}"
    ros2 topic pub -w 1 --once /pepper/dock_cmd std_msgs/String "data: dock"               # | undock
    ros2 topic pub -w 1 --once /pepper/battery/set std_msgs/Float32 "data: 15.0"
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

GT = ("/pepper/odom_groundtruth", "/sam/odom_groundtruth")
CMD = ("/pepper/cmd_vel", "/sam/cmd_vel")


def make(context):
    share = FindPackageShare("sam_coppelia").perform(context)
    arg = lambda k: LaunchConfiguration(k).perform(context)
    dock = os.path.join(share, "config", "dock.yaml")
    dirt = os.path.join(share, "config", "dirt.yaml")
    mapf = os.path.join(share, "maps", "house.yaml")
    st = {"use_sim_time": True}
    base = "visitors.launch.py" if arg("visitors") == "true" else "nav.launch.py"
    nodes = [
        Node(package="pepper_cleaning", executable="dock_station", output="screen", remappings=[GT],
             # frente de SAM: la punta de la huella de Nav2 está a 0.22 m delante de base_footprint
             parameters=[st, {"config": dock, "receiver_offset": 0.22}]),
        Node(package="pepper_cleaning", executable="battery_sim", output="screen", remappings=[GT],
             parameters=[st, {"initial": float(arg("battery"))}]),
        Node(package="sam_coppelia", executable="autodock", output="screen", remappings=[CMD],
             parameters=[st, {"config": dock, "low_battery": float(arg("low_battery"))}]),
        Node(package="sam_coppelia", executable="dirt_floor", output="screen", remappings=[GT],
             parameters=[st, {"config": dirt, "map": mapf, "world": "casa (config/house.yaml)"}]),
        Node(package="sam_coppelia", executable="cleaner", output="screen",
             parameters=[st, {"config": dirt, "map": mapf,
                              # 75 % de 0.4 m/s (MPPI de SAM); la simulación va a ~0.5× del tiempo real
                              "speed_percent": float(arg("speed"))}]),
    ]
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", base)),
        launch_arguments={"rviz": "false", "voice": arg("voice"), "log_file": arg("visitor_log")}.items())]
    if arg("rviz") == "true":
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "sam_cleaning.rviz")],
                            parameters=[st]))
    # cuando Nav2 ya está arriba (cleaner y autodock esperan a sus acciones de todos modos)
    actions.append(TimerAction(period=8.0, actions=nodes))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("visitors", default_value="false",
                              description="true: visitors.launch.py (atiende llamadas mientras limpia)"),
        DeclareLaunchArgument("voice", default_value="true",
                              description="con visitors:=true, voice_listener para la voz de la app"),
        DeclareLaunchArgument("battery", default_value="100.0", description="carga inicial [%]"),
        DeclareLaunchArgument("visitor_log", default_value="", description="con visitors:=true, JSONL de las llamadas"),
        DeclareLaunchArgument("low_battery", default_value="20.0", description="docking automático bajo este %"),
        DeclareLaunchArgument("speed", default_value="75.0", description="% de la velocidad máxima al limpiar"),
        OpaqueFunction(function=make),
    ])
