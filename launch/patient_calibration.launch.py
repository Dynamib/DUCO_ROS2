#!/usr/bin/python3.10
"""一键启动：标定节点 + 路径节点 + 艾灸执行服务"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            # 1. 患者坐标系标定（自动加载缓存，首次需终端交互）
            Node(
                package="patient_calibration",
                executable="calibrate",
                name="patient_calibration_node",
                output="screen",
            ),
            # 2. 经络路径采样（自动加载缓存，首次需终端交互）
            Node(
                package="patient_calibration",
                executable="path_teaching",
                name="path_teaching_node",
                output="screen",
            ),
            # 3. 艾灸执行 Action Server
            Node(
                package="patient_calibration",
                executable="moxibustion_server",
                name="moxibustion_real_robot_server",
                output="screen",
                parameters=[{"path_name": "default_path"}],
            ),
        ]
    )
