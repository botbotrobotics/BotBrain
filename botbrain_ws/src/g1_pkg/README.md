<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/robots.png" alt="" width="48" align="absmiddle"> g1_pkg</h1>

<p align="center"><b>Unitree G1 Humanoid Robot Hardware Interface Package</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

The `g1_pkg` package provides the ROS 2 hardware abstraction layer for the Unitree G1 humanoid robot. It delivers real-time telemetry, locomotion command execution, Livox MID360 streaming, and helper tools for system bringup.

## Package Purpose

This package connects the G1 to the ROS 2 ecosystem, enabling:

- **Hardware Communication**: native Unitree DDS interface for command/state exchange
- **Sensor Integration**: publishes battery, IMU, odometry, joint states, and TF
- **Motion Control**: consumes `cmd_vel_out`, changes Finite State Machine (FSM) modes (the robot’s internal Unitree locomotion state machine), and handles emergency stops
- **LiDAR Pipeline**: Livox MID360 driver plus PointCloud→LaserScan conversion

## Nodes

The hardware interface is a single **lifecycle node**, `robot_node`, for
predictable configuration, activation and teardown. It is launched alongside
`robot_state_publisher` and the LiDAR pipeline.

### Lifecycle Management

#### Common Lifecycle States

| State | Description |
|-------|-------------|
| **Unconfigured** | Freshly created node with no resources |
| **Configured** | Parameters loaded, publishers/subscribers/services created |
| **Active** | Full processing; topics/services are live |
| **Deactivated** | Resources kept but processing paused |
| **Finalized** | All resources cleaned before termination |

#### Standard Lifecycle Transitions

| Transition | Description |
|------------|-------------|
| `configure` | Declare parameters and initialize Unitree drivers |
| `activate` | Connect publishers/subscribers/services and start processing |
| `deactivate` | Stop publishing/commanding while keeping resources |
| `cleanup` | Destroy resources and close connections |
| `shutdown` | Immediate finalization with cleanup logic |

#### Managing Lifecycle States

```bash
# Check current state
ros2 lifecycle get /robot_node

# Standard sequence
ros2 lifecycle set /robot_node configure
ros2 lifecycle set /robot_node activate

# Pause and cleanup
ros2 lifecycle set /robot_node deactivate
ros2 lifecycle set /robot_node cleanup
```

> ℹ️ **Note**
>
> The `bot_state_machine` package automatically manages lifecycle transitions for all nodes during system startup and shutdown.

---

### robot_node

The single lifecycle node that talks to the robot. It both reads telemetry and
writes commands; earlier versions split this across a Python reader and a C++
writer, which are now one C++ node matching the other robot packages.

**Executable**: `robot_node` (`src/robot_node.cpp` + `src/robot.cpp` + `src/g1_driver/g1_driver.cpp`)

**Description**: Creates a `G1Driver` (official Unitree DDS), converts raw telemetry into `sensor_msgs`/`nav_msgs`, publishes `JointState` for all 23 actuators, broadcasts `odom` to `base_link`, accepts velocity commands, and exposes services for FSM control and emergency stop.

#### Publishers

All five topics share a single 20 Hz timer.

| Topic | Message Type | Rate | Description |
|-------|--------------|------|-------------|
| `battery` | `sensor_msgs/BatteryState` | 20 Hz | Battery voltage/current/SOC (frame `base`) |
| `joint_states` | `sensor_msgs/JointState` | 20 Hz | 23 joints; names come from `G1_JOINT_NAMES` in `include/types.hpp` |
| `odom` | `nav_msgs/Odometry` | 20 Hz | Frame `odom`, child `base_link` -- see the caveat below |
| `imu/data` | `sensor_msgs/Imu` | 20 Hz | Quaternion, gyro and acceleration (frame `imu_in_torso`) |
| `imu_temp` | `std_msgs/Float32` | 20 Hz | IMU temperature |

> ℹ️ **Note**
>
> **Odometry source.** x/y and velocity come from the robot's
> `rt/odommodestate` topic and stay at zero only until its first message arrives;
> z is fixed at the `base_link` height (0.77 m) and orientation comes from the IMU.

#### Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | `geometry_msgs/Twist` | Velocity commands. `linear.x` and `linear.y` are clamped to 0.6 m/s, `angular.z` to 1.0 rad/s. Ignored entirely while an emergency stop is latched |

> ℹ️ **Note**
>
> Telemetry does **not** arrive over ROS. `G1Driver` subscribes to the Unitree DDS
> channels `rt/lowstate`, `rt/lf/bmsstate` and `rt/odommodestate` directly (see
> `include/types.hpp`), so they never show up in `ros2 topic list` and this node
> reports no subscriptions for them.

#### Services

| Service Name | Service Type | Description |
|--------------|--------------|-------------|
| `mode` | `bot_custom_interfaces/srv/Mode` | Set the FSM: `zero_torque`, `damp`, `preparation`, `run` (walk: FSM 500, or 501 on a G1 with a free 3-DOF waist), `squat` (when it stands the robot up, it waits for the firmware's own switch to run and then switches back to walk); `start` calls the loco client's `Start()`. Waits up to 3 s for confirmation, then returns `"Timeout waiting for FSM mode"`. Also runs the arm gestures `face_wave`, `high_wave`, `right_kiss`, `clap` and `release_arm`, which leave the FSM unchanged, only work in `run` and answer once the gesture ends. Anything else returns `success: false` with `"Invalid mode"` |
| `current_mode` | `bot_custom_interfaces/srv/CurrentMode` | Get the current FSM state |
| `emergency_stop` | `std_srvs/srv/SetBool` | Full emergency sequence (stop, squat, damping) |

#### Parameters

Values defined in [`config/g1_params.yaml`](config/g1_params.yaml):

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `robot.keep_move` | bool | `false` | Keep continuous gait after commands |
| `robot.speed_mode` | int | `0` | Speed profile (`0`=1.0 m/s up to `3`=3.0 m/s) |
| `prefix` | string | `""` | Prefix for frame ids. The launch file leaves it empty |

> ℹ️ **Note**
>
> During `on_deactivate()` the node automatically issues `stop_move()` for safety.

---

### Livox MID360 Pipeline

Two additional components are launched alongside `robot_node`:

1. **livox_lidar_publisher**  
   - **Executable**: `livox_ros_driver2_node`  
   - **Config**: [`config/MID360_config.json`](config/MID360_config.json)  
   - **Output**: `pointcloud` (consumed by `pc2ls`)  
   - **Parameters**: `xfer_format`, `publish_freq`, `frame_id = mid360_link`, etc.

2. **pointcloud_to_laserscan_node**  
   - **Executable**: `pointcloud_to_laserscan_node`  
   - **Config**: [`config/pointcloud_to_laserscan_params.yaml`](config/pointcloud_to_laserscan_params.yaml)  
    - **Remappings**: `cloud_in → pointcloud`, `scan → scan`  
    - **Output**: `scan` (2D laser scan generated from the MID360 cloud)

## Launch Files

### robot_interface.launch.py

**Path**: [`launch/robot_interface.launch.py`](launch/robot_interface.launch.py)

**Description**: Brings up the G1 hardware interface. It launches:

1. `robot_state_publisher` -- publishes the TF tree from the xacro description
2. `robot_node` (C++ lifecycle node, parameters from `config/g1_params.yaml`)
3. `livox_MID360.launch.py` -- the LiDAR driver
4. `pc2ls.launch.py` -- `pointcloud_to_laserscan_node`

`robot_node` is started with `LD_LIBRARY_PATH` and `LD_PRELOAD` pointing at the
Unitree DDS libraries (`libddsc.so.0`, `libddscxx.so.0`); without them the
executable will not start.

#### Launch Arguments

None. Every node runs in the root namespace -- this launch file reads no
configuration, and `prefix` is left empty.

## Configuration Files

| File | Description |
|------|-------------|
| [`config/g1_params.yaml`](config/g1_params.yaml) | Parameters for `robot_node` (`robot.keep_move`, `robot.speed_mode`) |
| [`config/nav2_params.yaml`](config/nav2_params.yaml) | Nav2 tuning for humanoid kinematics (velocity limits, footprint) |
| [`config/MID360_config.json`](config/MID360_config.json) | Livox LiDAR networking and extrinsics |
| [`config/pointcloud_to_laserscan_params.yaml`](config/pointcloud_to_laserscan_params.yaml) | Height filters, min/max range, angular step for LaserScan |

### nav2_params.yaml

Navigation2 parameters tuned specifically for the Unitree G1 humanoid kinematics and dynamics.

**Path**: [`config/nav2_params.yaml`](config/nav2_params.yaml)

**Description**: Robot-specific tuning for the Nav2 stack including velocity limits, footprint, and controller settings tailored for humanoid locomotion. This file is typically loaded by `bot_navigation` when the `robot_model` is set to `g1`.

## Robot Description Files

- **XACRO**: [`xacro/`](xacro/) contains the robot description (`robot.xacro`).
- **Meshes**: [`meshes/`](meshes/) stores STL/DAE models for trunk, limbs, and accessories (visual + collision).

## Transforms (TF)

### TF Broadcasters

| Parent Frame | Child Frame | Source | Rate |
|--------------|-------------|--------|------|
| `odom` | `base_link` | `robot_node` (x/y from `rt/odommodestate`, z fixed at 0.77 m, orientation from the IMU) | 20 Hz |

The remaining kinematic tree is published by `robot_state_publisher` (launched by this package), which consumes the joint states emitted by `robot_node`.

### Auxiliary Frames

- **Cameras**: not part of the description. On the G1 they are for viewing only; the recommended one is the robot's head camera, plugged into the BotBrain Jetson (see [Camera Configuration](../../../README.md#camera-configuration)). The commented-out `d435_joint` in [`xacro/robot.xacro`](xacro/robot.xacro) is the head camera's mounting transform on the torso.  
- **LiDAR**: `mid360_link` provided by `robot_state_publisher` (from `xacro/robot.xacro`).  

These frames let perception and SLAM align lidar data with the humanoid base.

## Integration with BotBrain System

### Automatic Loading

This package is automatically launched by `bot_bringup` when `robot_model: "g1"` is selected inside the workspace-level `robot_config.yaml`:

```yaml
# robot_config.yaml
robot_configuration:
  robot_model: "g1"   # Triggers g1_pkg loading
```

The bringup pipeline then:

1. Reads `robot_model: "g1"` from the config file.
2. Resolves the package name `g1_pkg`.
3. Includes `g1_pkg/launch/robot_interface.launch.py` into the system launch.
4. Loads the humanoid description from `g1_pkg/xacro/robot.xacro`.

Once `bot_bringup` is running with `robot_model: "g1"`, all lifecycle nodes described above start automatically and `bot_state_machine` handles their transitions (configure → activate) during startup and shutdown.

## Usage

### Standalone Testing

```bash
# Source the workspace
source install/setup.bash

# Launch the full interface (outside bot_bringup)
ros2 launch g1_pkg robot_interface.launch.py

# Check running nodes
ros2 node list

# Expected output:
# /robot_state_publisher
# /robot_node
# /livox_lidar_publisher
# /pointcloud_to_laserscan_node

# Manually change lifecycle (example)
ros2 lifecycle set /robot_node activate
```

## Directory Structure

```
g1_pkg/
├── launch/
│   ├── robot_interface.launch.py     # Primary bringup (hardware + sensors)
│   ├── livox_MID360.launch.py        # Livox driver with dedicated config
│   └── pc2ls.launch.py               # PointCloud → LaserScan conversion
├── src/
│   ├── robot.cpp                     # Lifecycle node implementation
│   ├── robot_node.cpp                # main() wrapper
│   └── g1_driver/                    # Unitree DDS wrapper for the G1
├── include/
│   ├── robot.hpp                     # RobotNode class declaration
│   ├── types.hpp                     # DDS channel names, FSM ids, joint names
│   └── g1_driver/                    # Driver headers
├── config/
│   ├── g1_params.yaml                # robot_node parameters (speed_mode, keep_move)
│   ├── nav2_params.yaml              # Navigation parameters tuned for G1
│   ├── MID360_config.json            # Livox MID360 networking/extrinsics
│   └── pointcloud_to_laserscan_params.yaml  # PointCloud→LaserScan filters
├── xacro/                            # Reusable Xacro blocks
├── meshes/                           # DAE/STL visual & collision meshes
├── maps/                             # RTAB-Map databases + their .pgm/.yaml pairs
├── g1_setup.bash                     # Environment setup script
├── CMakeLists.txt / package.xml      # ROS 2 metadata
└── README.md                         # This file
```

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
