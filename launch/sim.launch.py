import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    maze = os.path.join(get_package_share_directory("ardupilot_gz_bringup"), "launch", "iris_maze.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start the Gazebo GUI"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(maze),
            launch_arguments={
                "lidar_dim": "2",
                "use_gz_sim_gui": LaunchConfiguration("gui"),
                "rviz": "false",
            }.items()),
    ])
