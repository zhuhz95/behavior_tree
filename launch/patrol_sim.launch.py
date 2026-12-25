"""一键启动完整巡航演示: Gazebo 仿真 + Nav2 + patrol_bt 行为树节点。

需要先安装课程仿真包 my_robot_description（ifr_sim_ws），其 launch 目录里有
sim.launch.py 和 nav2.launch.py。若没有该仿真环境，请分别启动自己的仿真与
Nav2，再运行 `ros2 launch patrol_bt patrol.launch.py`。

用法:
    ros2 launch patrol_bt patrol_sim.launch.py
    ros2 launch patrol_bt patrol_sim.launch.py gui:=true rviz:=true
    ros2 launch patrol_bt patrol_sim.launch.py map:=/path/to/my_map.yaml

时间线:
    0 s   启动 Gazebo / 机器人
    0 s   启动 Nav2 (内部 8 s 起定位层, 16 s 起导航层)
    30 s  启动 patrol_bt 节点, 等 Nav2 action server 就绪后开始巡航
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    patrol_share = get_package_share_directory("patrol_bt")
    sim_share = get_package_share_directory("my_robot_description")

    sim_launch = os.path.join(sim_share, "launch", "sim.launch.py")
    nav2_launch = os.path.join(sim_share, "launch", "nav2.launch.py")

    params_file = LaunchConfiguration("params_file")
    bt_xml = LaunchConfiguration("bt_xml")
    map_file = LaunchConfiguration("map")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    patrol_delay = LaunchConfiguration("patrol_delay")

    sim_actions = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            "gui": gui,
            "cleanup": "true",
        }.items(),
    )

    nav2_actions = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            "map": map_file,
            "rviz": rviz,
            "cleanup": "true",
            "use_sim_time": "true",
        }.items(),
    )

    patrol_node = Node(
        package="patrol_bt",
        executable="patrol_bt_node",
        name="patrol_bt",
        output="screen",
        parameters=[
            params_file,
            {"bt_xml": bt_xml, "use_sim_time": True},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "gui", default_value="false",
            description="启动 Gazebo 客户端窗口"),
        DeclareLaunchArgument(
            "rviz", default_value="false",
            description="启动 RViz2"),
        DeclareLaunchArgument(
            "map",
            default_value=os.path.join(patrol_share, "maps", "my_map.yaml"),
            description="Nav2 使用的地图 yaml（默认是 patrol_bt 自带的 my_map）"),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(patrol_share, "config", "patrol_params.yaml"),
            description="patrol_bt 参数 YAML"),
        DeclareLaunchArgument(
            "bt_xml",
            default_value=os.path.join(patrol_share, "behavior_trees", "patrol_tree.xml"),
            description="行为树 XML (BT.CPP v3 / Groot2 V3)"),
        DeclareLaunchArgument(
            "patrol_delay", default_value="30.0",
            description="等待仿真和 Nav2 启动后再启动巡航节点的秒数"),

        sim_actions,
        nav2_actions,
        TimerAction(period=patrol_delay, actions=[patrol_node]),
    ])
