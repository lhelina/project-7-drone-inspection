"""Launch the Gazebo model and the attitude controller."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration("world")
    wind = LaunchConfiguration("wind")
    gui = LaunchConfiguration("gui")
    px4_models = LaunchConfiguration("px4_models")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("inspection_world"),
                "launch",
                "sim.launch.py",
            )
        ),
        launch_arguments={
            "world": world,
            "wind": wind,
            "gui": gui,
            "px4_models": px4_models,
        }.items(),
    )

    controller = Node(
        package="attitude_control",
        executable="attitude_controller",
        name="attitude_controller",
        output="screen",
        parameters=[
            os.path.join(
                get_package_share_directory("attitude_control"),
                "config",
                "pid_params.yaml",
            ),
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="inspection_world"),
        DeclareLaunchArgument("wind", default_value="auto"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument(
            "px4_models",
            default_value=os.path.expanduser("~/PX4-gazebo-models/models"),
        ),
        sim,
        controller,
    ])
