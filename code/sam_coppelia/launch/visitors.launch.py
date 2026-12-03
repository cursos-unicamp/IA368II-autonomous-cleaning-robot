"""Visitantes en la casa: Nav2 + lugares + visitor_approach de SAM (CoppeliaSim abierto y en Play,
con la escena con personas: scenes/scene_house_sam.ttt).

    ros2 launch sam_coppelia visitors.launch.py
    ros2 topic pub --once /pepper/visitor_call std_msgs/String "data: hola"     # llamada a mano
    ros2 launch sam_coppelia visitors.launch.py log_file:=/ruta/calls.jsonl rviz:=false
    ros2 launch sam_coppelia visitors.launch.py voice:=false        # sin voice_listener (Whisper en la GPU)

voice:=true (por defecto) arranca voice_listener de pepper_visitors con source:=topic: transcribe las
frases que manda la app del teléfono por /pepper/voice/audio (chat por voz y pestaña Visitante; el
bridge es tools/sam_bridge.py). No usa el micrófono del PC.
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
    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav.launch.py")),
            launch_arguments={"rviz": LaunchConfiguration("rviz").perform(context)}.items()),
        Node(package="sam_coppelia", executable="visitor_approach", output="screen",
             remappings=[("/pepper/camera/front/image_raw", "/sam/camera/image_raw"),
                         ("/pepper/cmd_vel", "/sam/cmd_vel")],
             parameters=[{"use_sim_time": True,
                          "log_file": LaunchConfiguration("log_file").perform(context),
                          "search_pitch": 0.0,
                          # cámara de 320×240: las personas a 3–4 m salen con confianza ~0.4
                          "min_conf": 0.3,
                          # en la casa la gente está junto a paredes y muebles (en el museo, 0.2 m
                          # descartaba a quien tapaba un pedestal); el láser da la posición a ~0.1 m
                          "map_clearance": 0.1,
                          # las personas que caminan se paran 2–3 s en su ruta: con 2 s de observación
                          # parecían quietas. 4 s y 90 % de los puntos quietos las descartan.
                          "dwell": 4.0,
                          "static_frac": 0.9,
                          # sin nadie quieto a la vista: ir al punto más cercano y buscar otra vez (la barra
                          # tapa la cocina al láser desde el oeste del comedor). Entrada de la cocina
                          # (lugar `comedor`), pasillo, sala, distribuidor: [x, y, rumbo°] de config/places.yaml
                          "vantage_points": [3.1, 1.1, 180.0, 5.5, 0.75, 180.0, 2.9, -0.6, -120.0, 7.0, 2.2, 0.0]}]),
    ]
    if LaunchConfiguration("voice").perform(context) == "true":
        nodes.append(Node(
            package="pepper_visitors", executable="voice_listener", output="screen",
            # Whisper en portugués (2026-12-02: el profesor de la UNICAMP habla portugués; SAM responde en pt-BR)
            parameters=[{"source": "topic", "hotwords": "SAM", "language": "pt",
                         "keywords": ["sam", "san", "ola", "oi", "ei", "licenca", "desculpa", "venha", "vem",
                                      "ajuda", "pergunta", "robo", "robot"]}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("log_file", default_value=""),
        DeclareLaunchArgument("voice", default_value="true",
                              description="voice_listener (source:=topic) para la voz de la app"),
        OpaqueFunction(function=make),
    ])
