"""SAM completo en la casa: quieto hasta que lo llaman; charla; limpia o trae objetos según lo que le pidan.

CoppeliaSim abierto CON interfaz y en Play con la escena integrada (basureros, objetos sobre los muebles,
cámara `depth_cerca`, Bullet 400 iteraciones), con el ZMQ en `port` (23010 por defecto, como el resto de la casa):

    ros2 launch sam_coppelia house.launch.py                 # + python3 sam_coppelia/tools/sam_bridge.py (app)
    ros2 launch sam_coppelia house.launch.py port:=23000 rviz:=false voice:=false

Levanta:
  - cleaning.launch.py visitors:=true: Nav2 + lugares + visitor_approach (+ voz) + limpieza y base de carga
    (tareas 2–7, sin cambios);
  - el puente de Ervin (sam_manipulacion sam_bridge, por house_bridge: suelta el modo paso a paso al salir): juntas de brazos/manos/cadera por
    FollowJointTrajectory y la cámara RGB-D de la cabeza (sólo depth_cerca, 5 Hz). En la casa:
      publish_clock false (el /clock lo da clock_relay), publish_odom_tf false (la TF odom → base_footprint es de
      sam_ros2.lua), stop_on_exit false (si el puente se cierra no se detiene la casa). Corre en modo paso a paso:
      la simulación avanza al ritmo del puente; los scripts de la escena (sam_ros2.lua, cámara, personas) corren
      en cada paso igual que sin él;
  - robot_state_publisher con el URDF de SAM de Ervin (/pepper/joint_states) y move_group (MoveIt);
  - detector_gate: el detector de Ervin apagado salvo cuando sam_fetch manipula; mueve la cabeza por
    /pepper/head/yaw|pitch (el script de la cámara de SAM pisa cualquier otro objetivo de la cabeza);
  - sam_fetch (entorno ~/.venvs/sam_manip): /pepper/fetch → navegar, aproximación fina, coger, entregar.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def make(context):
    arg = lambda k: LaunchConfiguration(k).perform(context)
    share = get_package_share_directory("sam_coppelia")
    manip = get_package_share_directory("sam_manipulacion")
    port = int(arg("port"))
    st = {"use_sim_time": True}
    urdf = open(os.path.join(manip, "urdf", "sam.urdf")).read()
    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "cleaning.launch.py")),
        launch_arguments={"visitors": "true", "rviz": arg("rviz"), "voice": arg("voice"),
                          "battery": arg("battery"), "visitor_log": arg("visitor_log")}.items())
    # el puente necesita el cliente ZMQ de CoppeliaSim: con el Python del entorno de sam_manipulacion
    venv_py = os.path.join(os.environ.get("SAM_MANIP_VENV", os.path.expanduser("~/.venvs/sam_manip")), "bin", "python")
    bridge = [
        Node(package="sam_coppelia", executable="house_bridge", name="sam_bridge", output="screen", prefix=[venv_py],
             parameters=[{"port": port, "real_time_factor": 0.0, "camaras": "depth_cerca:5",
                          "publish_odom_tf": False, "publish_clock": False, "stop_on_exit": False}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
             parameters=[{"robot_description": urdf}, st],
             remappings=[("joint_states", "/pepper/joint_states")]),
    ]
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(manip, "launch", "move_group.launch.py")))
    detector = Node(package="sam_coppelia", executable="detector_gate", output="screen",
                    parameters=[st, {"head_pitch": 0.4}])
    log_file = arg("log_file") or os.path.join(os.path.expanduser("~"), ".ros", "sam_fetch.jsonl")
    fetch = Node(package="sam_coppelia", executable="sam_fetch", output="screen",
                 parameters=[{"port": port, "log_file": log_file, "photos": arg("photos") == "true"}])
    return [base, TimerAction(period=4.0, actions=bridge), TimerAction(period=10.0, actions=[move_group, detector]),
            TimerAction(period=20.0, actions=[fetch])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="23010", description="ZMQ remote API de CoppeliaSim"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("voice", default_value="true"),
        DeclareLaunchArgument("battery", default_value="100.0"),
        DeclareLaunchArgument("log_file", default_value="", description="JSONL de los pedidos de sam_fetch"),
        DeclareLaunchArgument("visitor_log", default_value="", description="JSONL de las llamadas (visitor_approach)"),
        DeclareLaunchArgument("photos", default_value="false", description="fotos del agarre (sam_skills.snap)"),
        OpaqueFunction(function=make),
    ])
