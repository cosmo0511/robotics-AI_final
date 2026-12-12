"""통합 미션 실행 (R6): Part A 노드 + SO-101 경로점 노드 + mission manager + 평가 노드.

먼저 Isaac Sim 을 통합 장면으로 실행한 뒤 (README 8절):
  ros2 launch mission_control mission.launch.py test_id:=I-01
mission manager 는 모든 구성 요소가 준비되면 사람 명령 없이 출발 → 도착 → 적재 → 완료를 진행한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("mission_control"), "config", "mission.yaml")
    part_a = os.path.join(get_package_share_directory("duckie_control"), "launch", "partA.launch.py")
    test_id = LaunchConfiguration("test_id")
    return LaunchDescription([
        DeclareLaunchArgument("test_id", default_value="I-00", description="시험 ID (README 9.4절)"),
        DeclareLaunchArgument("teleop", default_value="false",
                              description="R4 원격조작 노드도 실행 (미션 중에는 /so101/mode=waypoint 라 명령하지 않음)"),
        DeclareLaunchArgument("calib_file", default_value="/workspace/so101_project/teleop_calib.json"),
        # Part A: 출발과 LED green 은 mission manager 가 맡는다
        IncludeLaunchDescription(PythonLaunchDescriptionSource(part_a), launch_arguments={
            "auto_start": "false", "led_on_arrival": "false",
            "dock_csv": "~/duckie_tests/mission_dock.csv"}.items()),
        # Part B-1: 경로점 Pick-and-Place (시뮬레이션 시간)
        Node(package="so101_control", executable="waypoint_node", name="so101_waypoint",
             parameters=[cfg], output="screen"),
        Node(package="so101_control", executable="teleop_node", name="so101_teleop",
             parameters=[{"calib_file": LaunchConfiguration("calib_file")}], output="screen",
             condition=IfCondition(LaunchConfiguration("teleop"))),
        # 통합
        Node(package="mission_control", executable="mission_manager", name="mission_manager",
             parameters=[cfg, {"test_id": test_id}], output="screen"),
        Node(package="mission_control", executable="mission_evaluator", name="mission_evaluator",
             parameters=[cfg, {"test_id": test_id}], output="screen"),
    ])
