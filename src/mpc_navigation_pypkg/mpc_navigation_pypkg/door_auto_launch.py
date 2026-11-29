"""出入口自動通過の車いす側ノードをまとめて起動する。

  ros2 launch ./door_auto_launch.py

LiDAR (rslidar_sdk) と、GUIの指令を受ける既存ノード (togakushi2_launch.py) は別に起動しておくこと。
各ノードは単一ファイルのスクリプトなので、このファイルと同じフォルダで python3 として起動する
(door_planner_node / door_gui_bridge_node が同じフォルダのファイルを import するため)。
"""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess

HERE = os.path.dirname(os.path.realpath(__file__))
NODES = [
    "door_service_node.py",     # /detect_doors
    "door_planner_node.py",     # /plan_path
    "door_gui_bridge_node.py",  # GUI <-> サービス (UDP 12347)
]


def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(cmd=["python3", os.path.join(HERE, f)], cwd=HERE, output="screen", name=f[:-3])
        for f in NODES
    ])
