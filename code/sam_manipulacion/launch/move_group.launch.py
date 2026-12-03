"""move_group de SAM: URDF y SRDF generados (urdf/sam.urdf, config/sam.srdf), IK ajustado de la manipulación
en Gazebo, controladores servidos por sam_bridge. Sin RViz (rviz:=true para verlo).

    ros2 launch sam_manipulacion bridge.launch.py &
    ros2 launch sam_manipulacion move_group.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _setup(context):
    share = get_package_share_directory("sam_manipulacion")
    cfg = os.path.join(share, "config")
    b = (MoveItConfigsBuilder("sam", package_name="sam_manipulacion")
         .robot_description(file_path=os.path.join(share, "urdf", "sam.urdf"))
         .robot_description_semantic(file_path=os.path.join(cfg, "sam.srdf"))
         .robot_description_kinematics(file_path=os.path.join(cfg, "kinematics.yaml"))
         .joint_limits(file_path=os.path.join(cfg, "joint_limits.yaml"))
         .trajectory_execution(file_path=os.path.join(cfg, "moveit_controllers.yaml"))
         .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
         .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl"))
    sensors = LaunchConfiguration("sensors_3d").perform(context)
    if sensors:
        b = b.sensors_3d(file_path=os.path.abspath(sensors))
    mc = b.to_moveit_configs()
    nodes = [Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                  parameters=[mc.to_dict(), {"use_sim_time": True, "octomap_frame": "odom",
                                             "octomap_resolution": 0.025}],
                  remappings=[("joint_states", "/pepper/joint_states")])]
    if LaunchConfiguration("rviz").perform(context) == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", output="log",
                          parameters=[mc.robot_description, mc.robot_description_semantic,
                                      mc.robot_description_kinematics, {"use_sim_time": True}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sensors_3d", default_value=""),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
