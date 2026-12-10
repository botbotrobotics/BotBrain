<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/robots.png" alt="" width="48" align="absmiddle"> go2w_pkg</h1>

<p align="center"><b>Unitree Go2-W Wheeled Quadruped Robot Hardware Interface Package</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

The Go2W robot-specific package for the BotBrain platform. This package provides all the necessary components, configurations, and interfaces specifically designed for the Unitree Go2W wheeled-quadruped robot.

## Description

The `go2w_pkg` package is the robot-specific implementation for the Unitree Go2W. It bridges the Unitree SDK's DDS channels to the ROS 2 ecosystem, handling both sensor-data reading and robot-command writing in a single lifecycle node, `robot_node`.

## Directory Structure

```
go2w_pkg/
├── config/                               # Configuration files (.yaml)
│   ├── nav2_params.yaml                  # Nav2 navigation parameters
│   └── pointcloud_to_laserscan_params.yaml # Pointcloud to laserscan conversion config
├── include/                              # C++ headers
│   ├── driver/                           # Unitree SDK2 wrapper headers
│   ├── robot.hpp                         # RobotNode class declaration
│   └── types.hpp                         # DDS channel names and mode enums
├── launch/                               # Launch files
│   ├── pc2ls.launch.py                   # Pointcloud to laserscan converter launcher
│   └── robot_interface.launch.py         # Main Go2W robot interface launcher
├── maps/                                 # RTAB-Map databases and their .pgm/.yaml pairs
├── meshes/                               # 3D mesh files for robot visualization (URDF)
│   ├── base.dae                          # Robot base mesh
│   ├── calf_mirror.stl                   # Mirrored calf mesh
│   ├── calf.stl                          # Standard calf mesh
│   ├── foot.dae                          # Robot foot mesh
│   ├── go2w_interface.obj/.mtl           # Go2W mount interface mesh (with screws)
│   ├── hip.dae                           # Robot hip mesh
│   ├── left_wheel.dae                    # Left wheel mesh
│   ├── right_wheel.dae                   # Right wheel mesh
│   ├── thigh_mirror.dae                  # Mirrored thigh mesh
│   └── thigh.dae                         # Standard thigh mesh
├── src/                                  # C++ sources
│   ├── driver/                           # Unitree SDK2 wrapper
│   ├── robot.cpp                         # Lifecycle node implementation
│   └── robot_node.cpp                    # main() wrapper
├── urdf/                                 # Robot geometric modeling
│   └── robot.urdf                        # Go2W robot URDF description
├── CMakeLists.txt                        # Package build configuration
├── go2w_setup.bash                       # Go2W environment setup script
├── package.xml                           # ROS 2 package manifest
└── README.md                             # This file (You are here)
```

## Nodes

### `robot_node`

The single lifecycle node for the Go2W: it reads state, bridges the LiDAR, and
writes commands. Implemented in C++ (`src/robot.cpp` + `src/robot_node.cpp` +
`src/driver/`).

**Subscribes:**
| Topic | Type | Description |
|---|---|---|
| `cmd_vel_out` | `geometry_msgs/Twist` | Velocity commands (forwarded when not in emergency stop) |
| `/utlidar/cloud` | `sensor_msgs/PointCloud2` | Raw LiDAR cloud, subscribed with `SensorDataQoS` (best effort) |

> ℹ️ **Note**
>
> Robot state does **not** arrive over ROS, and commands do not leave over ROS.
> The driver subscribes to the Unitree DDS channels `rt/lf/sportmodestate` and
> `rt/lf/lowstate` directly (see `include/types.hpp`) and issues commands through
> the Unitree SDK2 C++ clients. Neither appears in `ros2 topic list`.

**Publishes:**
| Topic | Type | Description |
|---|---|---|
| `odom` | `nav_msgs/Odometry` | Robot odometry (~20 Hz) |
| `imu/data` | `sensor_msgs/Imu` | IMU orientation, angular velocity, linear acceleration |
| `imu_temp` | `std_msgs/Float32` | IMU temperature |
| `pointcloud` | `sensor_msgs/PointCloud2` | Republished LiDAR cloud (frame `radar`) -- see below |
| `battery` | `sensor_msgs/BatteryState` | Battery voltage, current, and state of charge |
| `joint_states` | `sensor_msgs/JointState` | All 16 joint positions and velocities |
| `motor_temp` | `bot_custom_interfaces/MotorTemperature` | Per-motor temperatures |
| `robot_status` | `bot_custom_interfaces/RobotStatus` | Emergency stop state and light state (10 Hz) |

Also broadcasts the `odom` to `base_link` TF transform.

#### The LiDAR bridge

Three things are rewritten on the way through, and each is load-bearing:

- **QoS.** The subscription uses `rclcpp::SensorDataQoS()` (best effort, latest
  cloud only), which matches Unitree's publisher whether it is reliable or best
  effort.
- **Timestamp.** The header is re-stamped with `this->now()`; the LiDAR's clock
  does not share an epoch with the ROS one.
- **Frame.** `utlidar_lidar` is rewritten to **`radar`**, the URDF link carrying
  the real mount transform, which `robot_state_publisher` puts on `/tf_static` as
  a direct child of `base_link`. Nobody publishes a TF for `utlidar_lidar`, so
  downstream consumers could not place the points.

The republisher is deliberately **reliable**, unlike its source: it feeds
`pointcloud_to_laserscan` and rosbridge, and a reliable publisher also satisfies
best-effort subscribers.

**Services:**
| Service | Type | Description |
|---|---|---|
| `mode` | `bot_custom_interfaces/Mode` | Switch mode: `damp`, `balance_stand`, `stand_up`, `stand_down` |
| `speed_level` | `bot_custom_interfaces/SpeedLevel` | Set speed level: `-1`, `0` or `1` |
| `current_mode` | `bot_custom_interfaces/CurrentMode` | Get current mode string |
| `emergency_stop` | `std_srvs/SetBool` | `data: true` stops motion and damps the robot; `data: false` releases the stop |
| `light_control` | `bot_custom_interfaces/LightControl` | Set LED brightness `[1-10]` or turn off |

> ℹ️ **Note**
>
> A **`cmd_vel` watchdog** runs at 100 ms: if `cmd_vel_out` goes silent while the
> robot is moving, the node brakes the base rather than letting the last command
> stand.

---

## Launch Files

### `robot_interface.launch.py`

Starts the full Go2W robot interface:
- `robot_state_publisher`, built from `urdf/robot.urdf` (read as plain text -- this package ships a pre-generated URDF rather than processing xacro at runtime)
- `robot_node`, the hardware interface lifecycle node
- Point cloud to laser scan (includes `pc2ls.launch.py`)

`robot_node` is started with `LD_LIBRARY_PATH` and `LD_PRELOAD` pointing at the
Unitree DDS libraries (`libddsc.so.0`, `libddscxx.so.0`); without them the
executable will not start.

The launch file reads no configuration -- `go2w_setup.bash` only applies the
static IP on `network_interface`, and the DDS interface comes from
`botbrain_ws/cyclonedds_config.xml`. Every node runs in the root namespace.

### `pc2ls.launch.py`

Converts the `pointcloud` topic to a `LaserScan` using the `pointcloud_to_laserscan` package, with parameters from `config/pointcloud_to_laserscan_params.yaml` (remaps `cloud_in` → `pointcloud`, `scan` → `scan`).

---

## Configuration

### `go2w_setup.bash`

Environment setup script that:
1. Reads `network_interface` from `robot_config.yaml`
2. Sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `CYCLONEDDS_URI` pointing to `cyclonedds_config.xml`
3. Configures the Ethernet interface with a static IP (`192.168.123.170/16`) to communicate with the Go2W

Source this script before launching the robot interface:
```bash
source botbrain_ws/src/go2w_pkg/go2w_setup.bash
```

### Camera serials & TFs

The Go2W RealSense cameras are identified by **serial number only** — no camera model to select. Serials live in the workspace-level [`robot_config.yaml`](../../robot_config.yaml) under `camera_serial_number` (`front`/`back`); a camera is launched only if its serial is present (`''` = no camera on that side). The `realsense2_camera` driver auto-detects the model (D435, D455, …). Find serials with `rs-enumerate-devices`.

Camera **TFs** (mounting position/orientation) are fixed joints in [`urdf/robot.urdf`](urdf/robot.urdf), parented to `botbrain_case` and published by `robot_state_publisher`:
- **Front:** `front_camera_joint` → `front_camera_link`, xyz `0.08 0.0175 0.043`, rpy `0 0 0`
- **Back:** `back_camera_joint` → `back_camera_link`, xyz `-0.08 -0.0175 0.043`, rpy `0 0 3.14159`

### `config/nav2_params.yaml`

Nav2 stack parameters (costmaps, planner, controller, behaviors). Frame ids are `map`, `odom`, and `base_link`.

`use_realtime_priority` is `false`: this edition grants no real-time scheduling
privileges to any container (Nav2 on Humble ignores this parameter).

---

## Dependencies

- `rclcpp`, `rclcpp_lifecycle`
- `unitree_sdk2` — Unitree SDK used to talk to the robot
- `bot_custom_interfaces` — Custom BotBrain service and message types
- `nav_msgs`, `sensor_msgs`, `geometry_msgs`, `std_msgs`, `std_srvs`
- `tf2_ros`
- `robot_state_publisher`, `pointcloud_to_laserscan`

---

## Contributing

1. **Create Feature Branch**: Create a new branch from `dev` named `feature/[name_of_feature]`
2. **Development**: Make your changes following the Go2W-specific patterns
3. **Testing**: Test with actual Go2W robot hardware
4. **Documentation**: Update this README with any new features or changes
5. **Submit Pull Request**: Create a pull request to the `dev` branch

---

> ℹ️ **Note**
>
> This package is specifically designed for the Unitree Go2W robot. Ensure the robot is powered on, the Ethernet interface is correctly configured via `go2w_setup.bash`, and the Unitree SDK DDS bridge is running before launching.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>