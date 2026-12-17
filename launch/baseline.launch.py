"""Baseline run (Member 1, M1.2): simulation + P-only baseline + evaluator.

    ros2 launch launch/baseline.launch.py                       # dev tower, headless
    ros2 launch launch/baseline.launch.py world:=bridge_pier gui:=true
    ros2 launch launch/baseline.launch.py world:=wind_turbine   # wind is on there
    ros2 launch launch/baseline.launch.py world:=moved_tags bag:=true

Arguments:
    world     world or scenario name (inspection_world/dev, wind_turbine/wind,
              bridge_pier/pier, moved_tags/moved)
    wind      auto (world default), true or false
    gui       true opens the Gazebo window
    evaluate  false skips the evaluator (run_evaluation.py campaign does this)
    label     controller name written in results/metrics.csv
    bag       true records a rosbag2 in bags/
    timeout   sim seconds after take-off before the evaluator gives up

The whole launch stops when the evaluator has written its results.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SCRIPTS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts")


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    world, wind = arg("world"), arg("wind")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("inspection_world"), "launch", "sim.launch.py")),
        launch_arguments={"world": world, "wind": wind, "gui": arg("gui")}.items())

    baseline = ExecuteProcess(
        cmd=[sys.executable, os.path.join(SCRIPTS, "run_baseline.py"), "--world", world],
        name="baseline", output="screen")

    actions = [sim, TimerAction(period=5.0, actions=[baseline])]

    if arg("evaluate").lower() == "true":
        cmd = [sys.executable, os.path.join(SCRIPTS, "run_evaluation.py"), "live",
               "--world", world, "--wind", wind, "--label", arg("label"),
               "--timeout", arg("timeout")]
        if arg("bag").lower() == "true":
            cmd.append("--bag")
        evaluator = ExecuteProcess(cmd=cmd, name="evaluator", output="screen")
        actions += [
            evaluator,
            RegisterEventHandler(OnProcessExit(
                target_action=evaluator,
                on_exit=[EmitEvent(event=Shutdown(reason="evaluation finished"))])),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="inspection_world"),
        DeclareLaunchArgument("wind", default_value="auto"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("evaluate", default_value="true"),
        DeclareLaunchArgument("label", default_value="baseline"),
        DeclareLaunchArgument("bag", default_value="false"),
        DeclareLaunchArgument("timeout", default_value="600"),
        OpaqueFunction(function=setup),
    ])
