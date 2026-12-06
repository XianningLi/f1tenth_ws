"""Real-odometry entry point; RB/LB gating is inherited from RPC."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("rpc")
    defaults = dict(config=share+"/config/hfrpc_cbf.yaml", cbf_mode="M",
                    odom_topic="/pf/pose/odom", drive_topic="/drive", joy_topic="/joy",
                    rviz="true")
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        Node(package="rpc", executable="hfrpc_cbf_node.py", name="hfrpc_cbf_node",
             output="screen", parameters=[LaunchConfiguration("config"),
                 {k: LaunchConfiguration(k) for k in ("cbf_mode", "odom_topic", "drive_topic", "joy_topic")}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", share+"/rviz/hfrpc_cbf.rviz"],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
