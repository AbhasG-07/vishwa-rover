"""Base-station launch file.

Usage:
  ros2 launch vishwa_base_bringup base.launch.py
  ros2 launch vishwa_base_bringup base.launch.py enable_camera_viewer:=false
  ros2 launch vishwa_base_bringup base.launch.py allow_unverified_config:=true enable_teleop:=false

The launch file validates configuration before starting any node. In the
shipped placeholder state it aborts unless allow_unverified_config:=true.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from vishwa_base_bringup.config_validator import ConfigValidationError, validate_config_dir

ARGUMENTS = [
    ("config_dir", "", "Configuration directory (default: share/vishwa_base_bringup/config)"),
    (
        "allow_unverified_config",
        "false",
        "Allow UNVERIFIED_PLACEHOLDERS configuration (software/bench tests only)",
    ),
    ("enable_teleop", "true", "Enable keyboard teleoperation (requires TTY or display)"),
    ("enable_joystick", "false", "Enable gamepad/joystick teleoperation instead of keyboard teleop"),
    ("enable_dashboard", "true", "Enable read-only rover dashboard monitoring"),
    ("enable_camera_viewer", "true", "Enable RTSP camera viewer supervision"),
    ("enable_diagnostics", "true", "Enable wireless link / ROS graph diagnostics"),
]


def _launch_setup(context, *args, **kwargs):
    default_config = str(PathJoinSubstitution([FindPackageShare("vishwa_base_bringup"), "config"]).perform(context))
    config_dir = LaunchConfiguration("config_dir").perform(context) or default_config
    allow_raw = LaunchConfiguration("allow_unverified_config").perform(context).strip().lower()
    allow_unverified = allow_raw in ("true", "1", "yes", "on")
    try:
        validate_config_dir(config_dir, allow_unverified=allow_unverified)
    except ConfigValidationError as exc:
        raise RuntimeError(str(exc)) from exc

    def enabled(name: str) -> bool:
        return LaunchConfiguration(name).perform(context).strip().lower() in ("true", "1", "yes", "on")

    def param_file(filename: str):
        return [PathJoinSubstitution([config_dir, filename])]

    keyboard_enabled = enabled("enable_teleop")
    joystick_enabled = enabled("enable_joystick")
    if keyboard_enabled and joystick_enabled:
        raise RuntimeError(
            "enable_teleop and enable_joystick are both true, but both publish /cmd_vel and would fight. "
            "Choose one: enable_joystick:=true enable_teleop:=false (or leave the keyboard default)."
        )

    actions = []
    if allow_unverified:
        actions.append(
            LogInfo(
                msg="WARNING: base launched with unverified/placeholder configuration (bench/software use only)."
            )
        )
    if keyboard_enabled:
        actions.append(
            Node(
                package="vishwa_teleop",
                executable="teleop_node",
                name="teleop_node",
                output="screen",
                parameters=param_file("teleop.yaml"),
            )
        )
    if joystick_enabled:
        actions.append(
            Node(
                package="vishwa_teleop",
                executable="joystick_node",
                name="joystick_node",
                output="screen",
                parameters=param_file("joystick.yaml"),
            )
        )
    if enabled("enable_dashboard"):
        # output="log" keeps periodic dashboard log lines out of the teleop TUI.
        actions.append(
            Node(
                package="vishwa_dashboard",
                executable="dashboard_node",
                name="dashboard_node",
                output="log",
                parameters=param_file("dashboard.yaml"),
            )
        )
    if enabled("enable_camera_viewer"):
        camera_config_dir = str(PathJoinSubstitution([config_dir, "cameras"]).perform(context))
        actions.append(
            Node(
                package="vishwa_camera_viewer",
                executable="camera_viewer_node",
                name="camera_viewer_node",
                output="log",
                parameters=param_file("camera_viewer.yaml") + [{"config_dir": camera_config_dir}],
            )
        )
    if enabled("enable_diagnostics"):
        actions.append(
            Node(
                package="vishwa_diagnostics",
                executable="diagnostics_node",
                name="diagnostics_node",
                output="log",
                parameters=param_file("diagnostics.yaml"),
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=description) for name, default, description in ARGUMENTS]
        + [OpaqueFunction(function=_launch_setup)]
    )
