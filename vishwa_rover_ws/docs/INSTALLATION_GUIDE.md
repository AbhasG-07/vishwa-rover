# Installation Guide

Validated reference environment: Ubuntu 22.04.5 LTS, ROS 2 Humble (`/opt/ros/humble`), Python 3.10, Fast DDS 2.6.12, `colcon`, g++ 11, ffmpeg, Arduino cores: Teensy 1.62.0 and ESP32 3.3.5. Raspberry Pi 4 runs the same Ubuntu 22.04 + ROS 2 Humble versions.

## 1. Layout

```
~/vishwa_base_ws/                 # base station workspace
  env.sh
  src/{vishwa_interfaces, vishwa_common, vishwa_teleop, vishwa_base_bringup,
       vishwa_camera_viewer, vishwa_dashboard, vishwa_diagnostics}
  scripts/{install_dependencies.sh, build_workspaces.sh, run_tests.sh, sync_shared.sh,
           base_start.sh, base_shutdown.sh, network_check.sh, camera_benchmark.sh}

~/vishwa_rover_ws/                # rover workspace
  env.sh
  src/{vishwa_interfaces, vishwa_common, vishwa_rover_bringup, vishwa_motor_controller,
       vishwa_teensy_bridge, vishwa_science_controller, vishwa_esp32_bridge,
       vishwa_robot_state, vishwa_safety, vishwa_camera_bridge, vishwa_diagnostics}
  firmware/{teensy_drive, esp32_science}
  docs/                           # all project documentation
  tests/                          # integration_sim.py + run_integration_sim.sh
  udev/99-vishwa.rules            # template, replace placeholders
  scripts/...                     # build/test/start/shutdown/network/camera tools
```

`vishwa_interfaces` and `vishwa_common` are canonical under `~/vishwa_rover_ws/src`; `sync_shared.sh` copies them to the base and verifies identity. Always run it after editing either shared package and rebuild both workspaces.

## 2. Operating system and ROS 2

On both computers (Ubuntu 22.04):

```bash
sudo apt update
sudo apt install -y software-properties-common curl gnupg lsb-release
# ROS 2 Humble apt repository (official instructions):
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
  sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
sudo apt update
sudo apt install -y ros-humble-ros-base ros-humble-rmw-fastrtps-cpp \
  ros-humble-launch ros-humble-launch-ros ros-humble-ament-cmake ros-humble-ament-cmake-python \
  ros-humble-ament-cmake-pytest python3-colcon-common-extensions build-essential cmake git
```

Additional packages required by these workspaces are installed by each workspace's script (run on both machines):

```bash
~/vishwa_rover_ws/scripts/install_dependencies.sh
# or ~/vishwa_base_ws/scripts/install_dependencies.sh
```

This installs: `ros-humble-rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `diagnostic_msgs`, `tf2_ros`, `rosidl-default-generators/runtime`, `python3-yaml`, `python3-serial`, `python3-pytest`, `python3-pygame`, `ffmpeg`, `iputils-ping`, `iperf3`, GStreamer tools/plugins. The `vishwa_interfaces`/`vishwa_common` packages have no external pip dependencies.

> If `install_dependencies.sh` is run on a machine with an existing ROS installation, apt may reinstall/upgrade packages; review its package list first if you pin versions.

## 3. Build workspaces

```bash
# Rover
source /opt/ros/humble/setup.bash
cd ~/vishwa_rover_ws
colcon build --symlink-install --event-handlers console_cohesion+

# Sync shared packages to base (after any shared edit)
~/vishwa_rover_ws/scripts/sync_shared.sh

# Base
source /opt/ros/humble/setup.bash
cd ~/vishwa_base_ws
colcon build --symlink-install --event-handlers console_cohesion+
```

Wrapper scripts `scripts/build_workspaces.sh` do the same. If you previously built without `--symlink-install`, remove `build/ install/ log/` before switching to symlink install (CMake refuses to replace the generated Python interface directory with a symlink).

Test:

```bash
~/vishwa_rover_ws/scripts/run_tests.sh
~/vishwa_base_ws/scripts/run_tests.sh
```

The rover script also runs firmware host protocol tests and, when `VISHWA_ARDUINO_CLI` is set to an `arduino-cli` executable, compiles both firmwares.

## 4. Firmware toolchains

### Teensy 4.1
1. Install Teensyduino / Teensy core 1.62.0+ (Arduino IDE Board Manager URL `https://www.pjrc.com/teensy/package_teensy_index.json`, or Arduino IDE 2 + Teensyduino installer).
2. Open `~/vishwa_rover_ws/firmware/teensy_drive/teensy_drive.ino`, select Board **Teensy 4.1**, USB Type **Serial**, port `/dev/ttyACM0`, Upload.
3. CLI equivalent (with existing Arduino config):
   ```bash
   arduino-cli compile --fqbn teensy:avr:teensy41 --warnings all ~/vishwa_rover_ws/firmware/teensy_drive
   arduino-cli upload  --fqbn teensy:avr:teensy41 -p /dev/ttyACM0 ~/vishwa_rover_ws/firmware/teensy_drive
   ```
4. **Before connecting motors**, edit `config.h` from the hardware datasheets/measurements (see `HARDWARE_CONNECTIONS.md`). The shipped firmware compiles and boots safely with `UnassignedMotorDriver`; it will report unconfigured and never energise outputs.

### ESP32
1. Install ESP32 Arduino core 3.x (Board Manager URL `https://espressif.github.io/arduino-esp32/package_esp32_index.json`), select **ESP32 Dev Module** (or actual board).
2. CLI equivalent:
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all ~/vishwa_rover_ws/firmware/esp32_science
   arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 ~/vishwa_rover_ws/firmware/esp32_science
   ```
3. Edit `firmware/esp32_science/config.h` for actual GPIOs, servo limits/presets/pulse range, relay polarity. Shipped pins are −1: boot-safe, pumps OFF, channels unconfigured.

Both firmwares compile with `-Wall -Wextra` warnings enabled; host protocol tests build with `-Werror`.

## 5. Serial device setup (rover)

After connecting Teensy and ESP32:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB*
udevadm info -a -n /dev/ttyACM0 | grep -E 'idVendor|idProduct|serial' | head
udevadm info -a -n /dev/ttyACM1 | grep -E 'idVendor|idProduct|serial' | head
```

Edit `~/vishwa_rover_ws/udev/99-vishwa.rules` (replace placeholders, add unique `ATTRS{serial}` if the boards share VID/PID):

```bash
sudo cp ~/vishwa_rover_ws/udev/99-vishwa.rules /etc/udev/rules.d/99-vishwa.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/vishwa-teensy /dev/vishwa-esp32
```

Add the rover user to `dialout` (`sudo usermod -aG dialout $USER`, re-login) or rely on the rule's `GROUP="dialout", MODE="0660"`.

## 6. Network setup

Follow `NETWORK_CONFIGURATION.md` for static IPs, Ubiquiti transparent bridge settings, Discovery Server, firewall. Minimal steps:

```bash
# Rover: static 192.168.10.20/24 on eth0 (NetworkManager example; adjust connection name)
nmcli con show
sudo nmcli con mod "<wired-connection>" ipv4.addresses 192.168.10.20/24 ipv4.method manual ipv6.method ignore
sudo nmcli con up "<wired-connection>"

# Base: static 192.168.10.10/24 on the cabled adapter
sudo nmcli con mod "<wired-connection>" ipv4.addresses 192.168.10.10/24 ipv4.method manual ipv6.method ignore
sudo nmcli con up "<wired-connection>"

ip -brief addr        # verify on both sides
ping -c 3 192.168.10.20
```

Cameras: configure static IPs .101/.102, H.264 1280×720@20, ~2 Mbps, RTSP path; export credentials on the base (and rover if needed) in `~/.bashrc` or a private env file:

```bash
export VISHWA_CAM_FRONT_USER=... VISHWA_CAM_FRONT_PASSWORD=...
export VISHWA_CAM_REAR_USER=...  VISHWA_CAM_REAR_PASSWORD=...
```

Edit rover and base `config/cameras/front.yaml` and `rear.yaml` with the actual RTSP path, identically. Never commit real credentials.

## 7. Environment and configuration validation

```bash
source ~/vishwa_rover_ws/env.sh
# env.sh sources /opt/ros/humble, install/setup.bash, setup_env.sh
# setup_env.sh renders ~/.config/vishwa/fastdds_rover.xml from config/network.yaml

ros2 run vishwa_rover_bringup validate_config --allow-unverified   # structural check while placeholders remain
ros2 run vishwa_rover_bringup validate_config                      # must pass after config_status: VERIFIED
```

On the base:

```bash
source ~/vishwa_base_ws/env.sh
ros2 run vishwa_base_bringup validate_config --allow-unverified
```

Check the environment: `echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION $FASTRTPS_DEFAULT_PROFILES_FILE` → `25 rmw_fastrtps_cpp /home/<user>/.config/vishwa/fastdds_{rover,base}.xml`.

## 8. Startup and shutdown

### Rover
```bash
source ~/vishwa_rover_ws/env.sh
~/vishwa_rover_ws/scripts/rover_start.sh
# or with bench overrides:
~/vishwa_rover_ws/scripts/rover_start.sh allow_unverified_config:=true enable_cameras:=false
# stop from another shell:
~/vishwa_rover_ws/scripts/rover_shutdown.sh
```
`rover_start.sh` validates that `VISHWA_LOCAL_IP` is assigned, starts `fastdds discovery -i 0 -l $VISHWA_DISCOVERY_SERVER_IP -p 11811` (background; `~/.ros/vishwa_discovery.log`, pid file), launches all nodes, and cleans up the server when the launch ends. `VISHWA_SKIP_IP_CHECK=1` bypasses only the IP presence check.

### Base
```bash
source ~/vishwa_base_ws/env.sh
~/vishwa_base_ws/scripts/base_start.sh
# second terminal for full-screen read-only dashboard:
source ~/vishwa_base_ws/env.sh
ros2 run vishwa_dashboard dashboard_node --ros-args -p tui:=true
# stop:
~/vishwa_base_ws/scripts/base_shutdown.sh
```
`base_start.sh` waits up to 30 s (`VISHWA_WAIT_ROVER_S`) for the rover Pi to answer ping; set `VISHWA_SKIP_ROVER_WAIT=1` to skip. Launch arguments can be appended (`base_start.sh enable_camera_viewer:=false`). Launch components can be toggled individually:

| Launch | Argument | Default |
|---|---|---|
| rover | `enable_motor_controller`, `enable_teensy_bridge`, `enable_esp32_bridge`, `enable_science_controller`, `enable_robot_state`, `enable_safety`, `enable_diagnostics`, `enable_cameras` | all `true` |
| rover | `config_dir`, `allow_unverified_config` | share config, `false` |
| base | `enable_teleop`, `enable_joystick`, `enable_dashboard`, `enable_camera_viewer`, `enable_diagnostics` | teleop `true`, joystick `false`, others `true` |
| base | `config_dir`, `allow_unverified_config` | share config, `false` |

`enable_joystick:=true` starts `joystick_node` instead of keyboard teleop; setting both `enable_teleop:=true` and `enable_joystick:=true` is rejected by `base.launch.py` because both publish `/cmd_vel`. Example joystick startup:

```bash
source ~/vishwa_base_ws/env.sh
~/vishwa_base_ws/scripts/base_start.sh enable_teleop:=false enable_joystick:=true
```

The Kzly Gamepad (`0079:181c`) uses `/dev/input/by-id/usb-Kzly_Gamepad-joystick` with `/dev/input/js0` fallback; no extra Python package is needed. The user needs read access to `/dev/input/js*` (console/seat ACL on the checked machine, otherwise add the user to the `input` group). See `GAMEPAD_MAPPING.md`.

Shutdown behaviour: base teleop exit publishes zero velocity and an E-stop request; rover launch termination stops bridges; Teensy/ESP32 watchdogs independently de-energise outputs. Because exiting teleop/E-stop latches the rover, the next run requires the confirmed `/rover/reset_emergency_stop` call after the stack is up. For a pure software quick run without hardware links, reset may be refused until emulated/real links are fresh.

## 9. Run the no-hardware integration simulation

```bash
source ~/vishwa_rover_ws/env.sh
~/vishwa_rover_ws/tests/run_integration_sim.sh
```
This is self-contained but uses DDS domain 25 and UDP port 11811 on localhost; stop other VISHWA stacks and any Discovery Server first. Expected tail: `INTEGRATION SIMULATION PASSED (21 checks).` Logs are under a `/tmp/vishwa_sim_*` directory.

## 10. Post-install verification checklist

```bash
source ~/vishwa_rover_ws/env.sh
ros2 pkg list | grep vishwa              # 11 rover packages
ros2 interface list | grep vishwa_interfaces
ros2 pkg executables | grep vishwa
```
Base: `ros2 pkg list | grep vishwa` → 7 packages.

- [ ] Both workspaces built; shared packages identical (`diff -rq`).
- [ ] `run_tests.sh` passes on both machines.
- [ ] Firmware compiled for the correct boards; host protocol tests pass.
- [ ] `udev` symlinks exist and are readable by the rover user.
- [ ] All `PLACEHOLDER` values replaced and `metadata.yaml` set to `VERIFIED`; `validate_config` passes without `--allow-unverified`.
- [ ] Environment variables and Fast DDS profiles generated on both sides; Discovery Server reachable (`ss -lunp | grep 11811` on rover).
- [ ] Physical E-stop, fuses and pump master switch verified before connecting loads.
