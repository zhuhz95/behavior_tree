"""启动行为树巡航节点（只启动 patrol_bt，不启动仿真 / Nav2）。

典型用法:
    ros2 launch patrol_bt patrol.launch.py
    ros2 launch patrol_bt patrol.launch.py params_file:=/path/to/my_params.yaml
    ros2 launch patrol_bt patrol.launch.py bt_xml:=/path/to/patrol_tree.xml

运行前 Nav2 的 bt_navigator 必须已经 active（navigate_to_pose 和
navigate_through_poses 两个 action server 可用）。patrol_bt_node 会等待它们。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("patrol_bt")

    params_file = LaunchConfiguration("params_file")
    bt_xml = LaunchConfiguration("bt_xml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(pkg_share, "config", "patrol_params.yaml"),
            description="patrol_bt 参数 YAML"),
        DeclareLaunchArgument(
            "bt_xml",
            default_value=os.path.join(pkg_share, "behavior_trees", "patrol_tree.xml"),
            description="行为树 XML (BT.CPP v3 / Groot2 V3)"),
        Node(
            package="patrol_bt",
            executable="patrol_bt_node",
            name="patrol_bt",
            output="screen",
            parameters=[
                params_file,
                {"bt_xml": bt_xml},
            ],
        ),
    ])
