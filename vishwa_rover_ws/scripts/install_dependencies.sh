#!/usr/bin/env bash
# Install OS/ROS dependencies needed by both VISHWA workspaces.
# Safe to re-run. Requires sudo for apt-get.
set -euo pipefail
if [ "$(id -u)" -eq 0 ]; then SUDO=""; else SUDO="sudo"; fi
${SUDO} apt-get update
${SUDO} apt-get install -y --no-install-recommends \
  build-essential cmake git curl \
  python3-yaml python3-serial python3-pytest python3-pygame python3-pip \
  ros-humble-rmw-fastrtps-cpp ros-humble-launch ros-humble-launch-ros \
  ros-humble-ament-cmake ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest \
  ros-humble-rclpy ros-humble-std-msgs ros-humble-geometry-msgs ros-humble-nav-msgs \
  ros-humble-sensor-msgs ros-humble-diagnostic-msgs ros-humble-tf2-ros \
  ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime \
  ffmpeg iputils-ping iperf3 \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-libav
echo "Dependencies installed. For firmware building install Arduino IDE/arduino-cli with Teensy and ESP32 cores (see docs/INSTALLATION_GUIDE.md)."
