<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  One Brain, any Bot.
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Website-000?logo=vercel&logoColor=white" alt="Website"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<h1 align="center">BotBrain ROS2 Workspace</h1>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Ubuntu_22.04-orange" alt="Ubuntu 22.04">
</p>

<p align="center">
  <a href="README.md"><img src="https://img.shields.io/badge/🇺🇸_English-green" alt="English"></a>
  <a href="../docs/i18n/software/README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="../docs/i18n/software/README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="../docs/i18n/software/README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="../docs/i18n/software/README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

## Overview

The **BotBrain Workspace** is a modular, open-source ROS2 framework for autonomous robot control, navigation and localization. Designed with a robot-agnostic architecture, it enables rapid development and deployment of advanced robotics applications across multiple platforms.

**Key Features:**
- 🤖 **Multi-Robot Support**: single codebase for Go2, Go2-W, G1, Tita and custom robots
- 🗺️ **Visual and LiDAR SLAM**: RTABMap-based localization with dual-camera support, or LiDAR-based on the G1
- 🎮 **Multiple Control Modes**: web interface and autonomous navigation
- 👁️ **AI Vision**: YOLO26 object detection
- 🐳 **Docker Ready**: containerized deployment with GPU acceleration
- 🔄 **Lifecycle Management**: robust node orchestration and failure recovery


## Table of Contents

- [Hardware Requirements](#hardware-requirements)
- [Quick Start](#quick-start)
- [Repository Structure](#repository-structure)
- [Creating a Custom Robot Package](#creating-a-custom-robot-package)
- [Package Overview](#package-overview)
- [Docker Services](#docker-services)
- [Configuration](#configuration)

## Hardware Requirements

### Supported Robot Platforms
- **Unitree Go2**
- **Unitree Go2-W**
- **Unitree G1**
- **Tita**
- **Custom Robots** - Follow the [Custom Robot Package Guide](#creating-a-custom-robot-package)

### Required Hardware
- **Robot Platform**: one of the supported robots above
- **Onboard Computer**:
  - Nvidia Jetson Orin Series or newer
- **Sensors**:
  - Intel RealSense cameras (for visual SLAM)
  - LiDAR (for LiDAR-based SLAM)
- **Network**:
  - Ethernet connection to the robot
  - Wi-Fi adapter (for remote control)

## Quick Start

### Launch Using Docker Compose

For containerized deployment, run these commands from the **repository root** (that is where
`docker-compose.yaml` lives):

```bash
# Start the robot stack the way the system does on boot
sudo systemctl start botbrain.service

# Or the same services by hand
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# A subset, while debugging
docker compose up -d state_machine bringup

# View logs
docker compose logs -f bringup

# Stop
sudo systemctl stop botbrain.service
```

> ⚠️ **Warning**
>
> **Always pass the service list.** The compose file declares no `profiles`, so
> a bare `docker compose up -d` starts all 17 services — including the `base`
> and `yolo_base` templates, the three builders, the dev containers, and the
> development and production web servers competing for the same port.

### Verify the System Is Running

ROS runs inside the containers, not on the host:

```bash
# Check active nodes
docker compose exec bringup bash -lc "ros2 node list"

# Check topics
docker compose exec bringup bash -lc "ros2 topic list"
```

### Developer Container

If you want to use the same Docker image for development, without creating a new service, you can run an interactive dev container:

```bash
# Start the dev container
docker compose up dev -d

# Open an interactive terminal
docker compose exec dev bash
```

Once the interactive terminal opens, you can use it to create, build and run new features that are not yet integrated into the Docker services.

## Repository Structure

```
botbrain_ws/
├── README.md                          # This file
├── robot_config.yaml                  # Main configuration file
├── robot_select.sh                    # Reads robot_model and sources the robot's setup on boot
├── cyclonedds_config.xml              # DDS configuration (generated by install.sh)
│
└── src/                               # ROS 2 packages
    │
    ├── Core System Packages
    │   ├── bot_bringup/               # Main launch and twist mux coordination
    │   ├── bot_custom_interfaces/     # Custom messages, services and actions
    │   └── bot_state_machine/         # Lifecycle and state management
    │
    ├── Navigation & Localization
    │   ├── bot_localization/          # RTABMap SLAM (visual and LiDAR)
    │   └── bot_navigation/            # Nav2 navigation stack
    │
    ├── Perception
    │   └── bot_yolo/                  # YOLO object detection
    │
    ├── Monitoring
    │   └── bot_jetson_stats/          # Jetson hardware monitoring
    │
    └── Robot-Specific Packages
        ├── go2_pkg/                   # Unitree Go2 hardware interface
        ├── go2w_pkg/                  # Unitree Go2W hardware interface
        ├── g1_pkg/                    # Unitree G1 hardware interface
        ├── tita_pkg/                  # Tita hardware interface
        └── your_robot_pkg/            # Your custom robot (see the guide below)
```

## Creating a Custom Robot Package

To add support for a new robot platform, follow this guide using [go2_pkg](src/go2_pkg) as a reference.

> ℹ️ **Note**
>
> The go2_pkg package communicates with the Unitree Go2 robot via ROS 2 topics (subscribing to Unitree's native ROS 2 topics and republishing them in BotBrain format). Your custom robot package can use topic-based communication, direct hardware APIs or SDK interfaces, depending on your robot's architecture. The idea is to create a standard interface between the botbrain_ws packages and the robot.

### Required Package Structure

Your custom robot package must follow this naming convention to work with all the packages: `{robot_model}_pkg`

```
{robot_model}_pkg/
├── package.xml                        # ROS 2 package manifest
├── CMakeLists.txt                     # Build configuration
├── README.md                          # Package documentation
├── launch/
│   └── robot_interface.launch.py     # REQUIRED: main interface launch file
├── config/
│   └── nav2_params.yaml               # REQUIRED: navigation parameters
├── scripts/
│   └── robot_node.py                  # REQUIRED (Python): the hardware interface node
│                                      #   -- or src/ + include/ if you write it in C++
├── xacro/
│   └── robot.xacro                    # REQUIRED: robot model (or urdf/robot.urdf)
├── maps/                              # REQUIRED: where RTAB-Map databases and
│                                      #   their .pgm/.yaml pairs are written
├── meshes/
│   └── *.dae, *.stl                   # Visual and collision meshes
└── {robot_model}_setup.bash           # REQUIRED: sourced on every boot
```

### Step-by-Step Guide

#### 1. Create a New ROS 2 Package

Create the package structure using the ROS 2 tools (if you do not have ROS 2 installed on the host, this can be done from the dev container):

```bash
cd src/
ros2 pkg create {robot_model}_pkg --build-type ament_cmake --dependencies rclcpp rclpy 
cd {robot_model}_pkg
```

Create the required directories:
```bash
mkdir -p launch config scripts xacro meshes maps
```

#### 2. Configure package.xml

Edit `package.xml` and add the required dependencies:
- Add `bot_custom_interfaces` as a dependency
- Update the package name, version, description and maintainer information
- Make sure all sensor message dependencies are included

#### 3. Configure CMakeLists.txt

Update the build configuration to install all package resources:
- Install the launch files directory
- Install the config directory
- Install scripts as executables
- Install the xacro, urdf and meshes directories

#### 4. Create the Hardware Interface Launch File

**CRITICAL**: Create `launch/robot_interface.launch.py` (exact name required)

This launch file must:
- Start your hardware interface as a `LifecycleNode` named `robot_node`, in the root namespace
- Start `robot_state_publisher` with your robot's description
- Use `LifecycleNode` from `launch_ros.actions`

Reference: see [go2_pkg/launch/robot_interface.launch.py](src/go2_pkg/launch/robot_interface.launch.py).

#### 5. Implement the Hardware Interface Node

**Create a single lifecycle node named `robot_node`** that both reads sensor data
and accepts commands. All four supported robots follow this shape — earlier
versions of BotBrain split reading and writing into two nodes, and that split is
gone.

This lifecycle node must:
- Initialize as a `LifecycleNode` named `robot_node`
- Implement the lifecycle callbacks: `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`
- In `on_configure`: create publishers for odometry, IMU, joint states and battery, and a subscriber for `cmd_vel_out`
- In `on_activate`: start the data-reading loop and begin forwarding velocity commands
- In `on_deactivate`: send a stop command (zero velocity) and stop publishing, while keeping connections open
- In `on_cleanup`: close hardware connections and release resources
- Optional: implement robot-specific services (mode switching, emergency stop, lights)

Publish in the **root namespace** — `odom`, `imu/data`, `joint_states`, `battery` —
and let `prefix`, if you support it, apply only to TF frame ids. Both
`bot_navigation` and the dashboard expect the unprefixed names.

A `cmd_vel` watchdog is worth adding: if `cmd_vel_out` goes silent while the
robot is moving, brake the base instead of letting the last command stand.
All four in-tree packages do this.

Reference: [tita_pkg/scripts/robot_node.py](src/tita_pkg/scripts/robot_node.py)
for a complete Python implementation, or `go2_pkg`, `go2w_pkg` and `g1_pkg`
for the C++ equivalent
([src/robot.cpp](src/go2_pkg/src/robot.cpp) + [src/robot_node.cpp](src/go2_pkg/src/robot_node.cpp)
+ [include/robot.hpp](src/go2_pkg/include/robot.hpp)). Either language works.

#### 6. Create Navigation Parameters

Create `config/nav2_params.yaml` with your robot's specifications. See the [Nav2 Documentation](https://docs.nav2.org/) for reference.

You will need to add a wildcard to the node configuration sections. See [go2_pkg/config/nav2_params.yaml](src/go2_pkg/config/nav2_params.yaml).

#### 7. Create the Robot Description (XACRO)

Create `xacro/robot.xacro` (or `urdf/robot.urdf`) with your robot's model:

Your XACRO file must define:
- `base_link` as the main robot body link
- `interface_link` as the interface part between the robot and BotBrain
- All robot joints and links (legs, arms, etc.)
- Sensor links (cameras, LiDAR, IMU)
- Visual meshes for RViz visualization
- Collision meshes for navigation
- Joint limits and dynamics
- Inertial properties

Reference: see [go2_pkg/xacro/robot.xacro](src/go2_pkg/xacro/robot.xacro).

#### 8. Create the Setup Script

**CRITICAL**: Create `{robot_model}_setup.bash` at the root of your package (exact
name required).

On every boot, `botbrain_ws/robot_select.sh` reads `robot_model` from
`robot_config.yaml`, builds the path
`src/{robot_model}_pkg/{robot_model}_setup.bash` and sources it. This is the
only hook you get to prepare the host before any container starts, and it is
where the in-tree packages configure the interface connected to the robot: they
read `network_interface` from `robot_config.yaml` and, in the Unitree packages,
give it a static IP on the robot's subnet via `nmcli`. The containers' DDS is
already configured by `docker-compose.yaml`.

**If this file is missing, the stack still starts, but the interface is not
configured** and the robot is unreachable. There is no error beyond a warning
line in the boot log, which makes this a slow one to diagnose. If your robot
needs no host-side setup, ship the file anyway, empty.

Reference: see [go2_pkg/go2_setup.bash](src/go2_pkg/go2_setup.bash).

#### 9. Configure the Workspace

Update the workspace `robot_config.yaml` (this can be done from install.sh):

```yaml
robot_configuration:
  robot_model: ""                      # Must match the package name without "_pkg"
  serial_number: ""                    # Robot serial number (optional)
  network_interface: ""                # Interface connected to the robot
  default_map: "dummy.db"              # Map database under {robot_model}_pkg/maps/ (can be changed later)
  camera_serial_number:                # '' on a side = no camera there
    front: ''
    back: ''
```

Camera serials are read from here for **every** robot model:
`realsense.launch.py` starts a driver for each side whose serial is filled
in.

**IMPORTANT**: The `robot_model` field must match the package name **without** the `_pkg` suffix:
- Package name: `your_robot_pkg`
- robot_model: `your_robot`

#### 10. Build and Test

The colcon install space is a **copy**, not a symlink: nothing you edit under
`src/` reaches a running node until the package is rebuilt.

From inside the dev container (`docker compose up dev -d && docker compose exec dev bash`):

```bash
# Build your package
cd /botbrain_ws
colcon build --packages-select your_robot_pkg

# Source the workspace
source install/setup.bash

# Test the hardware interface on its own
ros2 launch your_robot_pkg robot_interface.launch.py

# Add twist_mux on top (that is all bringup.launch.py does)
ros2 launch bot_bringup bringup.launch.py
```

`bringup.launch.py` is not the whole stack — it starts your robot interface and
`twist_mux`, nothing else. Localization, navigation, YOLO and the rosbridge the
dashboard connects to are separate compose services; bring up the real system
with `sudo systemctl start botbrain.service`, or by hand with the service list
from [Quick Start](#quick-start).

Or all at once, from the repository root, without opening a shell:

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select your_robot_pkg"
sudo systemctl restart botbrain.service
```

Editing `bot_custom_interfaces` invalidates every package that depends on it —
rebuild them all with `docker compose up builder_base`, after adding your
package to the `builder_base` list in `docker-compose.yaml`.

### Package Integration Points

The BotBrain system will automatically find and use your package based on these conventions:

1. **Package Name**: `{robot_model}_pkg` format
2. **Launch File**: `launch/robot_interface.launch.py` (exact name required)
3. **Navigation Config**: `config/nav2_params.yaml` (used by bot_navigation)
4. **Description Files**: `xacro/robot.xacro` or `urdf/robot.urdf` — each robot package loads its own model and starts `robot_state_publisher` from its `robot_interface.launch.py`
5. **Maps**: `maps/` — `bot_localization` resolves `src/{robot_model}_pkg/maps/` for the RTAB-Map database named by `default_map`, and writes the matching `.pgm`/`.yaml` pair beside it
6. **Setup Script**: `{robot_model}_setup.bash` at the package root, sourced by `robot_select.sh` on every boot

### Required Topics Your Package Must Provide

For full integration, your hardware interface must publish:

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `odom` | nav_msgs/Odometry | Robot odometry |
| `imu/data` | sensor_msgs/Imu | IMU data |
| `joint_states` | sensor_msgs/JointState | Joint positions/velocities |
| `battery` | sensor_msgs/BatteryState | Battery state, shown in the dashboard |

No rate is mandated. For reference, `go2_pkg`, `go2w_pkg` and `g1_pkg` publish
all of this from a single 20 Hz timer, while `tita_pkg` republishes each
message as it arrives from the robot. Use whatever your hardware sustains — Nav2
cares about `odom` and TF being continuous, not about a specific frequency.

And subscribe to:

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | geometry_msgs/Twist | Velocity commands from twist_mux |

### Required Transform

Your node must broadcast **`odom` → `base_link`**. Nav2 does not plan without it,
and `bot_localization` completes the chain by publishing `map` → `odom` on top.
The rest of the kinematic tree comes from `robot_state_publisher`, which your
`robot_interface.launch.py` starts from your description.

If your robot has no absolute position source, broadcast the transform anyway
with whatever you have, even if it is just a zero position and the IMU
orientation, so that `base_link` has a parent to hang from.


## Package Overview

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../docs/images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">Core System Packages</h3>
      <ul>
        <li><a href="src/bot_bringup"><b>bot_bringup</b></a> - Main launch coordination, twist multiplexer and system orchestration · <a href="src/bot_bringup/README.md">README</a></li>
        <li><a href="src/bot_state_machine"><b>bot_state_machine</b></a> - Lifecycle management, node coordination and system state control · <a href="src/bot_state_machine/README.md">README</a></li>
        <li><a href="src/bot_custom_interfaces"><b>bot_custom_interfaces</b></a> - Custom ROS 2 messages, services and actions · <a href="src/bot_custom_interfaces/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../docs/images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Navigation & Localization</h3>
      <ul>
        <li><a href="src/bot_localization"><b>bot_localization</b></a> - RTABMap SLAM with support for visual and LiDAR mapping · <a href="src/bot_localization/README.md">README</a></li>
        <li><a href="src/bot_navigation"><b>bot_navigation</b></a> - Nav2 navigation stack with robot-agnostic configuration · <a href="src/bot_navigation/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../docs/images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">Perception</h3>
      <ul>
        <li><a href="src/bot_yolo"><b>bot_yolo</b></a> - YOLO object detection with TensorRT acceleration · <a href="src/bot_yolo/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../docs/images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">Monitoring</h3>
      <ul>
        <li><a href="src/bot_jetson_stats"><b>bot_jetson_stats</b></a> - Jetson hardware monitoring (CPU, GPU, memory, temperatures) and Wi-Fi control · <a href="src/bot_jetson_stats/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td colspan="2" valign="top">
      <p align="center"><img src="../docs/images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Robot-Specific Packages</h3>
      <ul>
        <li><a href="src/go2_pkg"><b>go2_pkg</b></a> - Unitree Go2 hardware interface and description · <a href="src/go2_pkg/README.md">README</a></li>
        <li><a href="src/go2w_pkg"><b>go2w_pkg</b></a> - Unitree Go2W hardware interface and description · <a href="src/go2w_pkg/README.md">README</a></li>
        <li><a href="src/g1_pkg"><b>g1_pkg</b></a> - Unitree G1 hardware interface and description · <a href="src/g1_pkg/README.md">README</a></li>
        <li><a href="src/tita_pkg"><b>tita_pkg</b></a> - Tita hardware interface and description · <a href="src/tita_pkg/README.md">README</a></li>
      </ul>
    </td>
  </tr>
</table>

## Docker Services

The workspace includes multiple Docker services for containerized deployment:

The "Starts after" column is the order these services expect to come up in, not
something Docker enforces — the compose file declares no `depends_on`, so
starting one service never starts another.

| Service | Description | Auto-start | Starts after |
|---------|-------------|------------|--------------|
| `dev` | Development container (interactive) | No | - |
| `builder_base` | Builds the packages listed in `docker-compose.yaml` | No | - |
| `state_machine` | Lifecycle management service | Yes | - |
| `bringup` | Main robot bringup | Yes | state_machine |
| `rosbridge` | WebSocket bridge the dashboard connects to | Yes | bringup |
| `localization` | RTABMap localization | Yes | bringup |
| `navigation` | Nav2 navigation servers | Yes | localization |
| `yolo` | Object detection service | Yes | bringup |
| `jetson_stats` | Jetson hardware monitoring | Yes | - |
| `builder_yolo` | Builds the bot_yolo package | No | - |

### Docker Usage

All of these run from the **repository root**:

```bash
# Start the robot stack
sudo systemctl start botbrain.service

# Or the same services by hand — always with a service list
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# A single service. The compose file declares no depends_on, so nothing else
# is started along with it
docker compose up -d navigation

# View logs
docker compose logs -f bringup

# Stop
sudo systemctl stop botbrain.service
```

After changing code under `src/`, there is nothing for `docker compose build` to
do — the images come from Docker Hub. Rebuild the workspace:

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"
sudo systemctl restart botbrain.service
```

## Configuration

### Main Configuration File

The [robot_config.yaml](robot_config.yaml) file is the central configuration point:

```yaml
robot_configuration:

  # Robot type - determines which hardware package to launch
  robot_model: ""                   # Options: "go2", "go2w", "g1", "tita", "your_robot"

  # Robot serial number (optional)
  serial_number: ""

  # Network interface connected to the robot
  network_interface: ""             # Example: "eth0", "eno1"

  # Tita: internal namespace of the Tita robot
  tita_namespace: ""                # Only used when robot_model: "tita"

  # Wi-Fi configuration
  wifi_interface: ""                # Wi-Fi interface name (e.g., "wlan0")
  wifi_ssid: ""                     # Wi-Fi network SSID
  wifi_password: ""                 # Wi-Fi network password

  # Default map database (under {robot_model}_pkg/maps/); can be changed later
  default_map: "dummy.db"
```

### Network Configuration

The workspace uses CycloneDDS for ROS 2 communication. Configuration in [cyclonedds_config.xml](cyclonedds_config.xml).

The installer generates this file from `network_interface` in [robot_config.yaml](robot_config.yaml); if you change the interface later, adjust both.

### Systemd Autostart Service

The [botbrain.service](../utils/systemd/botbrain.service) file enables automatic startup on boot:

```bash
# Install the service (done by utils/install.sh)
sed "s|BOTBRAIN_WORKSPACE_PATH|$PWD|g" utils/systemd/botbrain.service | sudo tee /etc/systemd/system/botbrain.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable botbrain.service

# Manual control
sudo systemctl start botbrain.service   # Start now
sudo systemctl stop botbrain.service    # Stop
sudo systemctl status botbrain.service  # Check status

# View logs
journalctl -u botbrain.service -f
```

### Adding Support for New Robots

See the [Creating a Custom Robot Package](#creating-a-custom-robot-package) guide. Contributions that add support for new platforms are very welcome!

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../docs/images/brand/icon.png" width="110">
</p>
