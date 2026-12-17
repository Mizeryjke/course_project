import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import yaml

OVERRIDABLE = ("safe_margin", "max_speed", "tolerance", "smoothing", "offset_sign", "algorithm", "route")
SHARE = get_package_share_directory("uav_nav")


def number_or_text(value: str):
    try:
        return float(value)
    except ValueError:
        return value


def project_nodes(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    run_dir = os.path.abspath(LaunchConfiguration("run_dir").perform(context) or "runs/manual")
    overrides = {"use_sim_time": True, "scenario": scenario}
    for name in OVERRIDABLE:
        value = LaunchConfiguration(name).perform(context)
        if value != "":
            overrides[name] = number_or_text(value)
    with open(os.path.join(SHARE, "config", "scenarios.yaml"), encoding="utf-8") as handle:
        run_mission = yaml.safe_load(handle)[scenario].get("run_mission", True)

    shutdown_on_exit = []
    if not run_mission:
        check = Node(package="uav_nav", executable="system_check", output="screen",
                     parameters=[{"use_sim_time": True, "run_dir": run_dir}])
        shutdown_on_exit.append(check)
        nodes = [check]
    else:
        def node(executable, extra=None):
            return Node(package="uav_nav", executable=executable, output="screen",
                        parameters=[{**overrides, **(extra or {})}])
        obstacle = {}
        for axis in ("x", "y"):
            value = LaunchConfiguration(f"obstacle_{axis}").perform(context)
            if value != "":
                obstacle[f"obstacle_{axis}"] = float(value)
        seed = LaunchConfiguration("obstacle_seed").perform(context)
        if seed != "":
            obstacle["obstacle_seed"] = int(seed)
        manager = node("mission_manager")
        shutdown_on_exit.append(manager)
        nodes = [node("mission_logger", {"run_dir": run_dir}), node("safety_monitor"), node("planner"),
                 node("path_follower"), node("scenario_runner", obstacle), manager]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n, on_exit=[EmitEvent(event=Shutdown(
        reason="mission finished"))])) for n in shutdown_on_exit]
    return nodes + handlers


def generate_launch_description():
    args = [
        DeclareLaunchArgument("scenario", default_value="T2", description="T1..T5 from config/scenarios.yaml"),
        DeclareLaunchArgument("run_dir", default_value="", description="Directory for logs of this run"),
        DeclareLaunchArgument("obstacle_x", default_value=""),
        DeclareLaunchArgument("obstacle_y", default_value=""),
        DeclareLaunchArgument("obstacle_seed", default_value=""),
        DeclareLaunchArgument("use_slam", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
    ] + [DeclareLaunchArgument(name, default_value="", description="override of config/params.yaml")
         for name in OVERRIDABLE]
    slam = Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                output="log", parameters=[os.path.join(SHARE, "config", "slam_toolbox.yaml")],
                condition=IfCondition(LaunchConfiguration("use_slam")))
    rviz = Node(package="rviz2", executable="rviz2", output="log",
                arguments=["-d", os.path.join(SHARE, "rviz", "uav_nav.rviz")],
                parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))
    return LaunchDescription(args + [slam, rviz, OpaqueFunction(function=project_nodes)])
