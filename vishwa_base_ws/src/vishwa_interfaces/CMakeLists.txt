cmake_minimum_required(VERSION 3.8)
project(vishwa_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

set(VISHWA_INTERFACE_FILES
  "msg/WheelCommand.msg"
  "msg/WheelFeedback.msg"
  "msg/MotorStatus.msg"
  "msg/MotorFault.msg"
  "msg/EmergencyStop.msg"
  "msg/EmergencyStopRequest.msg"
  "msg/SafetyState.msg"
  "msg/Heartbeat.msg"
  "msg/ScienceServoCommand.msg"
  "msg/ScienceServoStatus.msg"
  "msg/SciencePumpCommand.msg"
  "msg/SciencePumpStatus.msg"
  "msg/RoverStatus.msg"
  "msg/BatteryStatus.msg"
  "msg/CameraStatus.msg"
  "srv/ResetEmergencyStop.srv"
  "srv/ResetScience.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${VISHWA_INTERFACE_FILES}
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
