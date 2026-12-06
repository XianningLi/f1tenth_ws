"""One-command virtual ego + traffic + HFRPC-CBF + RViz, isolated drive topics."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("rpc")
    return LaunchDescription([
        DeclareLaunchArgument("cbf_mode", default_value="M"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="rpc", executable="hfrpc_cbf_sim.py", output="screen"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(share+"/launch/hfrpc_cbf_launch.py"),
            launch_arguments=dict(cbf_mode=LaunchConfiguration("cbf_mode"),
                                  rviz=LaunchConfiguration("rviz"),
                                  odom_topic="/hfrpc_cbf_demo/odom",
                                  drive_topic="/hfrpc_cbf_demo/drive",
                                  joy_topic="/hfrpc_cbf_demo/joy").items()),
    ])
