"""Single launch file for all VISHWA rover onboard nodes.

Usage:
  ros2 launch vishwa_rover_bringup rover.launch.py
  ros2 launch vishwa_rover_bringup rover.launch.py enable_cameras:=false
  ros2 launch vishwa_rover_bringup rover.launch.py allow_unverified_config:=true  # bench only

Hardware-dependent nodes are never started before config_validator validates the
configuration. With the shipped placeholder configuration the launch aborts
with a clear list of missing items unless allow_unverified_config:=true.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from vishwa_rover_bringup.config_validator import ConfigValidationError, validate_config_dir

ARGUMENTS = [
    ("config_dir", "", "Configuration directory (default: share/vishwa_rover_bringup/config)"),
    (
        "allow_unverified_config",
        "false",
        "Allow UNVERIFIED_PLACEHOLDERS configuration (software/bench tests only; never for live motors)",
    ),
    ("enable_motor_controller", "true", "Enable the six-motor velocity controller"),
    ("enable_teensy_bridge", "true", "Enable the Teensy 4.1 serial bridge"),
    ("enable_esp32_bridge", "true", "Enable the ESP32 science serial bridge"),
    ("enable_science_controller", "true", "Enable the science command validation/reset service"),
    ("enable_robot_state", "true", "Enable rover state aggregation, odometry TF and battery monitor"),
    ("enable_safety", "true", "Enable the independent safety manager"),
    ("enable_diagnostics", "true", "Enable onboard system diagnostics"),
    ("enable_cameras", "true", "Enable camera reachability status nodes (no video via ROS)"),
]


def _launch_setup(context, *args, **kwargs):
    default_config = str(PathJoinSubstitution([FindPackageShare("vishwa_rover_bringup"), "config"]).perform(context))
    config_dir = LaunchConfiguration("config_dir").perform(context) or default_config
    allow_raw = LaunchConfiguration("allow_unverified_config").perform(context).strip().lower()
    allow_unverified = allow_raw in ("true", "1", "yes", "on")
    try:
        validate_config_dir(config_dir, allow_unverified=allow_unverified)
    except ConfigValidationError as exc:
        raise RuntimeError(str(exc)) from exc

    def enabled(name: str) -> bool:
        return LaunchConfiguration(name).perform(context).strip().lower() in ("true", "1", "yes", "on")

    def params(filename: str):
        return [PathJoinSubstitution([config_dir, filename])]

    actions = []
    if allow_unverified:
        actions.append(
            LogInfo(
                msg="WARNING: rover launched with unverified/placeholder configuration. "
                "Motors and pumps must not be connected/energised in this mode."
            )
        )

    if enabled("enable_motor_controller"):
        actions.append(
            Node(
                package="vishwa_motor_controller",
                executable="motor_controller",
                name="motor_controller",
                output="screen",
                parameters=params("motors.yaml"),
            )
        )
    if enabled("enable_teensy_bridge"):
        actions.append(
            Node(
                package="vishwa_teensy_bridge",
                executable="teensy_bridge",
                name="teensy_bridge",
                output="screen",
                parameters=params("teensy_bridge.yaml"),
            )
        )
    if enabled("enable_esp32_bridge"):
        actions.append(
            Node(
                package="vishwa_esp32_bridge",
                executable="esp32_bridge",
                name="esp32_bridge",
                output="screen",
                parameters=params("esp32_bridge.yaml"),
            )
        )
    if enabled("enable_science_controller"):
        actions.append(
            Node(
                package="vishwa_science_controller",
                executable="science_controller",
                name="science_controller",
                output="screen",
                parameters=params("science_controller.yaml"),
            )
        )
    if enabled("enable_robot_state"):
        actions.append(
            Node(
                package="vishwa_robot_state",
                executable="robot_state",
                name="robot_state",
                output="screen",
                parameters=params("robot_state.yaml"),
            )
        )
    if enabled("enable_safety"):
        actions.append(
            Node(
                package="vishwa_safety",
                executable="safety_manager",
                name="safety_manager",
                output="screen",
                parameters=params("safety.yaml"),
            )
        )
    if enabled("enable_diagnostics"):
        actions.append(
            Node(
                package="vishwa_diagnostics",
                executable="diagnostics_node",
                name="diagnostics_node",
                output="screen",
                parameters=params("diagnostics.yaml"),
            )
        )
    if enabled("enable_cameras"):
        camera_config_dir = str(PathJoinSubstitution([config_dir, "cameras"]).perform(context))
        actions.append(
            Node(
                package="vishwa_camera_bridge",
                executable="camera_status",
                name="camera_status",
                output="screen",
                parameters=params("camera_bridge.yaml") + [{"config_dir": camera_config_dir}],
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=description) for name, default, description in ARGUMENTS]
        + [OpaqueFunction(function=_launch_setup)]
    )
