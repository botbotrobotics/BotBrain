<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/robots.png" alt="" width="48" align="absmiddle"> go2_pkg</h1>

<p align="center"><b>Unitree Go2 Quadruped Robot Hardware Interface Package</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

The `go2_pkg` package provides the ROS 2 hardware abstraction layer for Unitree Go2 quadruped robots. It handles bidirectional communication with the robot, sensor data publishing, command execution, video streaming, and robot-specific services.


## Package Purpose

This package interfaces with the Unitree Go2 robot through ROS 2 topics, enabling:

- **Hardware Communication**: Real-time bidirectional data exchange with Go2 robot
- **Sensor Integration**: Publishing odometry, IMU, joint states, and battery data
- **Motion Control**: Receiving and executing velocity commands from twist_mux
- **Video Streaming**: Publishing camera feeds 
- **Robot Services**: Mode switching, gait control, pose adjustment, and safety features
- **Controller Integration**: Translating joystick inputs to robot-specific commands

## Nodes

The hardware interface is a single **lifecycle node**, `robot_node`, giving
managed state transitions for robust startup, shutdown and error recovery. It is
launched alongside `robot_state_publisher` and the pointcloud-to-laserscan
pipeline, neither of which is a lifecycle node.

### Lifecycle Management

#### Common Lifecycle States

| State | Description |
|-------|-------------|
| **Unconfigured** | Initial state after node creation, no resources allocated |
| **Configured** | Resources created (publishers, subscribers, services), ready to activate |
| **Active** | Node fully operational, processing data and executing functions |
| **Deactivated** | Node paused, resources maintained but processing stopped |
| **Finalized** | All resources cleaned up, node ready for termination |

#### Standard Lifecycle Transitions

| Transition | Description |
|------------|-------------|
| `configure` | Allocate resources (create publishers, subscribers, services) |
| `activate` | Start processing (begin publishing, accepting commands) |
| `deactivate` | Pause processing (stop publishing but maintain resources) |
| `cleanup` | Destroy resources (close connections, free memory) |
| `shutdown` | Emergency cleanup and immediate termination |

#### Managing Lifecycle States

```bash
# Check current state
ros2 lifecycle get /robot_node

# Transition through states
ros2 lifecycle set /robot_node configure
ros2 lifecycle set /robot_node activate

# Deactivate (pause)
ros2 lifecycle set /robot_node deactivate

# Cleanup (release resources)
ros2 lifecycle set /robot_node cleanup
```

> ℹ️ **Note**
>
> The `bot_state_machine` package automatically manages lifecycle transitions for all nodes during system startup and shutdown.

---

### robot_node

The single lifecycle node that talks to the robot: it reads state, bridges the
LiDAR, and writes commands.

**Executable**: `robot_node` (C++ -- `src/robot_node.cpp` + `src/robot.cpp` + `src/driver/`)

**Description**: Wraps the Unitree SDK2 clients (`SportClient`, `RobotStateClient`,
`VuiClient`, `ObstaclesAvoidClient`), publishes standard ROS 2 sensor messages,
re-publishes the L1 LiDAR cloud, and exposes the robot's services.

#### Publishers

The six state topics below share a single 20 Hz timer; `pointcloud` and `robot_status` are driven separately.

| Topic | Message Type | Rate | Description |
|-------|--------------|------|-------------|
| `odom` | `nav_msgs/Odometry` | 20 Hz | Frame `odom`, child `base_link` |
| `imu/data` | `sensor_msgs/Imu` | 20 Hz | Orientation, angular velocity, acceleration (frame `imu`) |
| `joint_states` | `sensor_msgs/JointState` | 20 Hz | All 16 leg joints (including the feet) |
| `battery` | `sensor_msgs/BatteryState` | 20 Hz | Voltage, current, percentage, health (frame `base`) |
| `imu_temp` | `std_msgs/Float32` | 20 Hz | IMU temperature in Celsius |
| `motor_temp` | `bot_custom_interfaces/msg/MotorTemperature` | 20 Hz | Per-motor temperatures |
| `pointcloud` | `sensor_msgs/PointCloud2` | per incoming cloud | The L1 LiDAR cloud, re-framed -- see below |
| `robot_status` | `bot_custom_interfaces/msg/RobotStatus` | 0.5 Hz | Emergency-stop and light state |

#### Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | `geometry_msgs/Twist` | Velocity commands from twist_mux (`linear.x`, `linear.y`, `angular.z`) |
| `/utlidar/cloud` | `sensor_msgs/PointCloud2` | Raw cloud from the robot's own L1 LiDAR |

> ℹ️ **Note**
>
> Robot state does **not** arrive over ROS, and commands do not leave over ROS.
> The driver subscribes to the Unitree DDS channels `rt/lf/sportmodestate` and
> `rt/lf/lowstate` directly (see `include/types.hpp`) and issues commands through
> the SDK2 C++ clients. Neither shows up in `ros2 topic list`, so the only ROS
> subscriptions this node reports are the two above.

##### The LiDAR bridge

The raw cloud needs three things rewritten on the way through, and each one is
load-bearing:

- **QoS.** The subscription uses `rclcpp::SensorDataQoS()` (best effort) because
  Unitree's publisher is best effort. A reliable subscription matches nothing and
  receives silence.
- **Timestamp.** The header is re-stamped with `this->now()`; the LiDAR's own
  clock does not share an epoch with the ROS one.
- **Frame.** `utlidar_lidar` is rewritten to **`radar`**, the URDF link that
  carries the real mount transform (`radar_joint`) and that
  `robot_state_publisher` puts on `/tf_static` as a direct child of `base_link`.
  Nobody publishes a TF for `utlidar_lidar`, so anything downstream would fail to
  place the points.

The republisher is deliberately **reliable**, unlike its source: it feeds
`pointcloud_to_laserscan` and rosbridge, and a reliable publisher also satisfies
best-effort subscribers, so neither side can miss it over a QoS mismatch.

#### Services

| Service Name | Service Type | Description |
|--------------|--------------|-------------|
| `mode` | `bot_custom_interfaces/srv/Mode` | Switch operational mode: `damp`, `balance_stand`, `stand_up`, `stand_down`, `sit` |
| `speed_level` | `bot_custom_interfaces/srv/SpeedLevel` | Set speed level |
| `pose` | `bot_custom_interfaces/srv/Pose` | Set body pose (roll, pitch, yaw) |
| `current_mode` | `bot_custom_interfaces/srv/CurrentMode` | Query the current operational mode |
| `emergency_stop` | `std_srvs/srv/SetBool` | Trigger emergency stop (halts all motion) |
| `light_control` | `bot_custom_interfaces/srv/LightControl` | Control the robot's LED lights |
| `obstacle_avoidance` | `bot_custom_interfaces/srv/ObstacleAvoidance` | Enable/disable onboard obstacle avoidance |

#### Parameters

The node takes no parameters.

> ℹ️ **Note**
>
> - A **`cmd_vel` watchdog** runs at 100 ms: if `cmd_vel_out` goes silent while the
>   robot is moving, the node brakes the base rather than letting the last command
>   stand.
> - On `activate`, the node runs an initialization sequence:
>   1. Sends `stand_down` to lay the robot on the ground
>   2. Disables **MCF (Motion Control Framework)** mode and switches to **Sport Mode**
> - On `deactivate`, the node sends a stop command (zero velocity) for safety.

---

## Launch Files

### robot_interface.launch.py

Main hardware interface launcher.

**Path**: [launch/robot_interface.launch.py](launch/robot_interface.launch.py)

**Description**: Brings up the Go2 hardware interface. Lifecycle transitions are
driven by `bot_state_machine`, not by this file.

#### What Gets Launched

1. **robot_state_publisher**: publishes the TF tree from the xacro description
2. **robot_node**: the hardware interface lifecycle node
3. **pc2ls.launch.py**: `pointcloud_to_laserscan_node`, turning the L1 cloud into a `LaserScan`

#### Launch Arguments

None. Every node runs in the root namespace.

#### Usage

```bash
# Launch Go2 hardware interface
ros2 launch go2_pkg robot_interface.launch.py

# Verify nodes are running
ros2 node list          # /robot_state_publisher, /robot_node, /pointcloud_to_laserscan_node

# Check lifecycle states
ros2 lifecycle list /robot_node
ros2 lifecycle get /robot_node
```

> ℹ️ **Note**
>
> This launch file is automatically included by `bot_bringup` when `robot_model: "go2"` in `robot_config.yaml`.

## Configuration Files

### nav2_params.yaml

Navigation2 parameters tuned specifically for Unitree Go2 quadruped kinematics and dynamics.

**Path**: [config/nav2_params.yaml](config/nav2_params.yaml)

**Description**: Robot-specific tuning for Nav2 stack including velocity limits, acceleration limits, footprint, and controller parameters optimized for quadruped locomotion.

This file is automatically loaded by `bot_navigation` when Go2 is selected.

`use_realtime_priority` is `false`: this edition grants no real-time scheduling
privileges to any container, so Nav2's upstream default would fail at startup.
The file also carries no `map_saver`, `route_server`, `velocity_smoother` or
`collision_monitor` blocks -- none of those nodes is launched here. `map_saver`
in particular now lives in `bot_localization`'s `rtab_manager.launch.py`.


### Camera configuration

Go2 cameras are identified by **serial number only** — there is no per-package camera config file and no camera model to pick. The `realsense2_camera` driver auto-detects the RealSense model (D435, D455, …) from the connected device.

**Serial numbers** live in the workspace-level [`robot_config.yaml`](../../robot_config.yaml), under `camera_serial_number`:

```yaml
robot_configuration:
  camera_serial_number:
    front: '123456789012'   # front RealSense serial ('' = no front camera)
    back: '210987654321'    # rear RealSense serial ('' = no rear camera)
```

A camera is launched only if its serial is present: two serials → both cameras, one → that camera only, none → no camera. Keep the serials quoted (`realsense2_camera` rejects integer serials). Find them with `rs-enumerate-devices`.

**Camera TFs** (mounting position/orientation) are fixed joints in [`xacro/robot.xacro`](xacro/robot.xacro), parented to `botbrain_case` and published by `robot_state_publisher`:

| Joint | Child link | Origin `xyz` | Origin `rpy` |
|---|---|---|---|
| `front_camera_joint` | `front_camera_link` | `0.0758 0.0175 0.035` | `0 0 0` |
| `back_camera_joint` | `back_camera_link` | `-0.0758 -0.0175 0.035` | `0 0 3.14159` |

## Robot Description Files

### XACRO Files

Located in [xacro/](xacro/) directory:

- **robot.xacro**: Main Go2 robot description including body and leg assemblies
- **leg.xacro**: Leg kinematic chain (hip, thigh, calf joints)
- **const.xacro**: Constants and measurements (link lengths, masses, inertias)
- **materials.xacro**: Visual material definitions for RViz

### Meshes

Located in [meshes/](meshes/) directory:

Visual and collision meshes in DAE/STL format:
- `trunk.dae` - Robot body
- `hip.dae` - Hip joint
- `thigh.dae` / `thigh_mirror.dae` - Thigh links
- `calf.dae` / `calf_mirror.dae` - Calf links
- `foot.dae` - Foot contact links

These files are used by `robot_state_publisher` for visualization in RViz and by Nav2 for collision detection.

## Transforms (TF)

### TF Broadcasters

`robot_node` broadcasts a transform from the robot's odometry:

| Parent Frame | Child Frame | Source | Rate |
|--------------|-------------|--------|------|
| `odom` | `base_link` | `robot_node` | 20 Hz |

Complete robot kinematic tree is published by `robot_state_publisher`, launched from this package's `robot_interface.launch.py` using the model in `xacro/`.

## Integration with BotBrain System

### Automatic Loading

This package is automatically loaded by `bot_bringup` when configured:

```yaml
# robot_config.yaml
robot_configuration:
  robot_model: "go2"  # Triggers go2_pkg loading
```

The bringup system:
1. Reads `robot_model: "go2"`
2. Constructs package name: `go2_pkg`
3. Includes `go2_pkg/launch/robot_interface.launch.py`
4. Loads description from `go2_pkg/xacro/robot.xacro`


## Usage

### Standalone Testing

Test Go2 interface without full system:

```bash
# Source workspace
source install/setup.bash

# Launch Go2 interface only
ros2 launch go2_pkg robot_interface.launch.py

# In another terminal, check nodes
ros2 node list

# Expected output:
# /robot_state_publisher
# /robot_node
# /pointcloud_to_laserscan_node
```

## Directory Structure

```
go2_pkg/
├── launch/
│   ├── robot_interface.launch.py     # Main hardware interface launcher
│   └── pc2ls.launch.py               # PointCloud to LaserScan conversion
│
├── src/
│   ├── robot.cpp                     # Lifecycle node implementation
│   ├── robot_node.cpp                # main() wrapper
│   └── driver/                       # Unitree SDK2 wrapper
│
├── include/
│   ├── robot.hpp                     # RobotNode class declaration
│   ├── types.hpp                     # DDS channel names and mode enums
│   └── driver/                       # Driver headers
│
├── config/
│   ├── nav2_params.yaml              # Navigation parameters for Go2
│   └── pointcloud_to_laserscan_params.yaml  # PointCloud to LaserScan filters
├── xacro/
│   ├── robot.xacro                   # Main robot description
│   ├── leg.xacro                     # Leg kinematic chain
│   ├── const.xacro                   # Constants and measurements
│   └── materials.xacro               # Visual materials
│
├── meshes/
│   ├── trunk.dae                     # Body mesh
│   ├── hip.dae                       # Hip joint meshes
│   ├── thigh.dae, thigh_mirror.dae   # Thigh meshes
│   ├── calf.dae, calf_mirror.dae     # Calf meshes
│   └── foot.dae                      # Foot mesh
│
├── maps/                             # RTAB-Map databases + their .pgm/.yaml pairs
│
├── go2_setup.bash                    # Environment setup script
├── CMakeLists.txt                    # Build configuration
├── package.xml                       # Package manifest
└── README.md                         # This file
```


---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
