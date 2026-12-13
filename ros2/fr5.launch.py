"""Launch six independent ROS 2 nodes from a source checkout."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration


ROOT = Path(__file__).resolve().parents[1]
DEFAULTS = dict(headless="false", device="cpu", seed="7", count="5", speed="0.025",
                static="false", seconds="120", domain="47", report=".runtime/fr5/ros2.json")


def processes(context, extra_env=None):
    args = {key: LaunchConfiguration(key).perform(context) for key in DEFAULTS}
    for key in ("static", "headless"):
        if args[key] not in ("true", "false"):
            raise ValueError(f"{key} must be true or false")
    for file in (".venv/bin/python", ".venv-fr5/bin/python", "models/fr5-yolo11n.pt",
                 ".runtime/fr5/scene.xml"):
        if not (ROOT/file).is_file():
            raise FileNotFoundError(f"Missing {file}, see learning guide section 14")
    env = dict(ROS_DOMAIN_ID=args["domain"], ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               FR5_SEED=args["seed"], FR5_COUNT=args["count"], FR5_DEVICE=args["device"],
               LIBGL_ALWAYS_SOFTWARE="1", YOLO_CONFIG_DIR=str(ROOT/".runtime/yolo"))
    env.update(extra_env or {})
    actions = []
    for role in ("camera", "yolo", "tracker", "planner", "controller", "simulation"):
        cmd = [str(ROOT/".venv/bin/python"), "-u", "-m", "sorting.fr5_ros", role]
        local = env.copy()
        if role == "camera":
            local["MUJOCO_GL"] = "egl"
        if role == "simulation":
            local["MUJOCO_GL"] = "glfw"
            cmd.extend(["--grasp-mode", "contact", "--software-rendering"])
            for key in ("seed", "count", "speed", "seconds", "report"):
                cmd.extend(["--"+key, args[key]])
            for key in ("static", "headless"):
                if args[key] == "true":
                    cmd.append("--"+key)
        actions.append(ExecuteProcess(cmd=cmd, name=role, cwd=str(ROOT), additional_env=local,
                                      output="screen", on_exit=[Shutdown(reason=role+" exited")]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()]
                             + [OpaqueFunction(function=processes)])
