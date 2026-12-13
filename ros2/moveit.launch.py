"""FR5 planning and RViz visualization, without hardware trajectory execution."""

import importlib.util
import os
from pathlib import Path
import sys

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sorting.fr5_description import parameters

spec = importlib.util.spec_from_file_location("fr5_launch", ROOT/"ros2/fr5.launch.py")
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)


def processes(context):
    args = {k: LaunchConfiguration(k).perform(context) for k in ("domain", "rviz", "blocked")}
    if any(args[k] not in ("true", "false") for k in ("rviz", "blocked")):
        raise ValueError("rviz and blocked must be true or false")
    overlay = ROOT/".runtime/moveit/root"
    prefix = overlay/"opt/ros"/os.environ["ROS_DISTRO"]
    env = dict(ROS_DOMAIN_ID=args["domain"], ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               LIBGL_ALWAYS_SOFTWARE="1", FR5_MOVEIT="1", FR5_BLOCKED=args["blocked"])
    for key, paths in {
        "AMENT_PREFIX_PATH": [prefix],
        "LD_LIBRARY_PATH": [prefix/"lib", prefix/"lib/x86_64-linux-gnu", overlay/"usr/lib/x86_64-linux-gnu"],
        "PYTHONPATH": [prefix/f"lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages"]
    }.items():
        env[key] = os.pathsep.join([str(p) for p in paths if p.exists()] + [os.getenv(key, "")])
    config = ROOT/".runtime"/("moveit-"+str(int(args["domain"]))+".yaml")
    params = parameters()
    config.write_text(yaml.safe_dump({
        "/move_group": {"ros__parameters": params},
        "/robot_state_publisher": {"ros__parameters": dict(
            robot_description=params["robot_description"], use_sim_time=True,
            publish_frequency=50.0, ignore_timestamp=True)}
    }, width=100000))
    actions = base.processes(context, extra_env=env)
    for package, exe in (("robot_state_publisher", "robot_state_publisher"),
                         ("moveit_ros_move_group", "move_group")):
        executable = next((Path(base_dir)/"lib"/package/exe
                           for base_dir in env["AMENT_PREFIX_PATH"].split(os.pathsep)
                           if (Path(base_dir)/"lib"/package/exe).is_file()), None)
        if executable is None:
            raise FileNotFoundError(f"Missing {package}. Run bash scripts/prepare_moveit.sh")
        cmd = [str(executable), "--ros-args", "--params-file", str(config),
               "-r", "joint_states:=/fr5/joint_states"]
        local = env.copy()
        if exe == "move_group" and os.environ["ROS_DISTRO"] == "lyrical":
            # Keep the plugin resident through rclcpp callback teardown on Lyrical 2.15.2.
            plugin = executable.parents[1]/"libmoveit_move_group_default_capabilities.so"
            local["LD_PRELOAD"] = (str(plugin) + ":" + os.getenv("LD_PRELOAD", "")).rstrip(":")
        actions.append(ExecuteProcess(cmd=cmd, additional_env=local, output="screen",
                                      on_exit=[Shutdown(reason=exe+" exited")]))
    if args["rviz"] == "true":
        display = {k: env[k] for k in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE",
                                         "LIBGL_ALWAYS_SOFTWARE")}
        display["QT_QPA_PLATFORM"] = "xcb"
        if os.environ["ROS_DISTRO"] == "lyrical" and os.getenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") == "rmw_fastrtps_cpp":
            display["LD_PRELOAD"] = ("librmw_fastrtps_cpp.so:" + os.getenv("LD_PRELOAD", "")).rstrip(":")
        actions.append(ExecuteProcess(
            cmd=["rviz2", "-d", str(ROOT/"ros2/fr5.rviz"), "--ros-args", "-p", "use_sim_time:=true"],
            additional_env=display, output="screen"))
    return actions


def generate_launch_description():
    defaults = dict(base.DEFAULTS, rviz="true", blocked="false", report=".runtime/fr5/moveit.json")
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=processes)])
