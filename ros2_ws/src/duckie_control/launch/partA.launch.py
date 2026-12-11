"""Part A 실행: duckie_base + line_follower (+ dock_evaluator, robot_state_publisher)

  ros2 launch duckie_control partA.launch.py                 # 주행 + 시험 기록
  ros2 launch duckie_control partA.launch.py follower:=false # R1 시험 (LED·모터·카메라만)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("duckie_control"), "config", "line_follower.yaml")
    desc_share = get_package_share_directory("duckie_description")
    robot_desc = ParameterValue(Command([
        "xacro ", os.path.join(desc_share, "urdf", "duckiebot.urdf.xacro"),
        " params:=", os.path.join(desc_share, "config", "duckiebot_params.yaml")]), value_type=str)
    follower = LaunchConfiguration("follower")
    evaluator = LaunchConfiguration("evaluator")
    return LaunchDescription([
        DeclareLaunchArgument("follower", default_value="true", description="라인 추종 노드 실행"),
        DeclareLaunchArgument("evaluator", default_value="true", description="시험 기록 노드 실행 (ground truth 평가 전용)"),
        Node(package="duckie_control", executable="duckie_base", name="duckie_base", parameters=[cfg], output="screen"),
        Node(package="duckie_control", executable="line_follower", name="line_follower", parameters=[cfg],
             output="screen", condition=IfCondition(follower)),
        Node(package="duckie_control", executable="dock_evaluator", name="dock_evaluator", parameters=[cfg],
             output="screen", condition=IfCondition(evaluator)),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="duckie_state_publisher",
             parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
             remappings=[("joint_states", "/duckie/joint_states")]),
    ])
