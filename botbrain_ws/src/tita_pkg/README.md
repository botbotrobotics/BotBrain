<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/robots.png" alt="" width="48" align="absmiddle"> tita_pkg</h1>

<p align="center"><b>Tita Robot Hardware Interface Package</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

The `tita_pkg` package provides the ROS 2 hardware abstraction layer for Tita robots. It handles bidirectional communication with the robot, sensor data publishing, command execution, and robot-specific services through topic bridging.

## Package Purpose

This package bridges the Tita robot's internal ROS 2 topics with the BotBrain framework, enabling:

- **Topic Bridging**: Communication between the Tita internal namespace and BotBrain system
- **Sensor Integration**: Publishing odometry, IMU, joint states, battery, and perception data
- **Motion Control**: Receiving and executing velocity commands from twist_mux
- **Robot Services**: Mode switching via service calls

## Nodes

The hardware interface is a single **lifecycle node**, `robot_node`, providing managed state transitions for robust startup, shutdown, and error recovery. It is launched alongside `robot_state_publisher`, which is not a lifecycle node.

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

The single lifecycle node that bridges the Tita to BotBrain. It both reads the
Tita's telemetry and forwards commands back to it; earlier versions split this
across `tita_read.py` and `tita_write.py`, which are now one node.

**Executable**: `robot_node.py`

**Description**: Subscribes to the Tita's own topics (under `tita_namespace`),
republishes them as standard BotBrain topics, and forwards velocity commands the
other way as `LocomotionCmd`. Runs on a `MultiThreadedExecutor`.

> ℹ️ **Note**
>
> **Two different prefixes, and only one of them touches topics.**
> `tita_namespace` is the namespace the *Tita's own* topics live under, and it is
> read from `robot_config.yaml`. `prefix` applies to **TF frame ids only** -- no
> published or subscribed topic is ever prefixed. Everything this node publishes
> sits in the root namespace.

#### Publishers

| Topic | Message Type | Rate | Description |
|-------|--------------|------|-------------|
| `odom` | `nav_msgs/Odometry` | per incoming message | Bridged from the Tita chassis controller |
| `imu/data` | `sensor_msgs/Imu` | per incoming message | Re-framed to `{prefix}imu_link` |
| `joint_states` | `sensor_msgs/JointState` | per incoming message | Leg joint positions and velocities |
| `battery` | `sensor_msgs/BatteryState` | 1 Hz | Left and right packs aggregated; publishes nothing until **both** have been seen at least once |
| `pointcloud` | `sensor_msgs/PointCloud2` | per incoming message | Re-framed to `{prefix}left_camera` |
| `camera/image` | `sensor_msgs/Image` | per incoming message | Re-framed to `{prefix}right_camera` |
| `{tita_namespace}/command/user/command` | `tita_locomotion_interfaces/msg/LocomotionCmd` | on command | Locomotion commands forwarded to the Tita controller |

> ℹ️ **Note**
>
> Every bridged message is re-stamped with the node's own clock, so the Tita's
> original timestamps are discarded.

#### Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | `geometry_msgs/Twist` | Velocity commands from twist_mux |
| `{tita_namespace}/chassis/odometry` | `nav_msgs/Odometry` | Tita internal odometry |
| `{tita_namespace}/imu_sensor_broadcaster` | `sensor_msgs/Imu` | Tita internal IMU |
| `{tita_namespace}/joint_states` | `sensor_msgs/JointState` | Tita internal joint states |
| `{tita_namespace}/system/battery/left` | `sensor_msgs/BatteryState` | Left battery pack |
| `{tita_namespace}/system/battery/right` | `sensor_msgs/BatteryState` | Right battery pack |
| `{tita_namespace}/perception/camera/point_cloud` | `sensor_msgs/PointCloud2` | Tita perception point cloud |
| `{tita_namespace}/perception/camera/image/raw` | `sensor_msgs/Image` | Tita camera images |

#### Services

| Service Name | Service Type | Description |
|--------------|--------------|-------------|
| `mode` | `bot_custom_interfaces/srv/Mode` | Switch operational mode. `stand_up` and `stand_down` are translated to `transform_up` / `transform_down`; any other string is passed through verbatim as `fsm_mode` |

#### Parameters

| Parameter Name | Type | Default Value | Description |
|----------------|------|---------------|-------------|
| `prefix` | string | `""` | Prefix for **frame ids only** (`odom`, `base_link`, ...) |
| `tita_namespace` | string | `""` | The Tita's own internal namespace, read from `robot_config.yaml` |

**Behaviour worth knowing**:

- **`cmd_vel` watchdog.** A 10 Hz timer publishes a zero-velocity `LocomotionCmd`
  if `cmd_vel_out` has been silent for more than 0.3 s while the last command was
  non-zero, logging `cmd_vel_out silent for >0.3s while moving -- stopping base`.
  This replaces the zero-velocity heartbeat the upstream stack used to send.
- **`fsm_mode` is pinned to `balance`** on every forwarded `cmd_vel`.
- **`use_sdk` retry.** On `activate` the node sets `use_sdk=true` via
  `{tita_namespace}/active_command_node/set_parameters` from a daemon thread, with
  up to 10 attempts 10 s apart. It can therefore keep retrying for roughly 100 s
  after activation before logging
  `Failed to set use_sdk parameter after all retry attempts`.

## Launch Files

### robot_interface.launch.py

Main hardware interface launcher.

**Path**: [launch/robot_interface.launch.py](launch/robot_interface.launch.py)

**Description**: Brings up the Tita hardware interface. Lifecycle transitions are
driven by `bot_state_machine`, not by this file.

#### What Gets Launched

1. **robot_state_publisher**: publishes the TF tree from the xacro description
2. **robot_node**: the bridge and command forwarder

#### Launch Arguments

None - Configuration read from workspace [robot_config.yaml](../../robot_config.yaml)

#### Configuration Source

This launch file reads a single key, `tita_namespace`. Every node runs in the
root namespace.

```yaml
robot_configuration:
  tita_namespace: "tita3036731"    # Tita internal namespace (unique per robot)
```

#### Usage

```bash
# Launch Tita hardware interface
ros2 launch tita_pkg robot_interface.launch.py

# Verify nodes are running
ros2 node list          # /robot_state_publisher and /robot_node

# Check lifecycle states
ros2 lifecycle list /robot_node
ros2 lifecycle get /robot_node
```

> ℹ️ **Note**
>
> This launch file is automatically included by `bot_bringup` when `robot_model: "tita"` in `robot_config.yaml`.

## Configuration Files

### nav2_params.yaml

Navigation2 parameters tuned specifically for Tita robot kinematics and dynamics.

**Path**: [config/nav2_params.yaml](config/nav2_params.yaml)

**Description**: Robot-specific tuning for Nav2 stack including velocity limits, footprint, and controller parameters optimized for Tita's locomotion.

This file is automatically loaded by `bot_navigation` when Tita is selected.

`use_realtime_priority` is `false`: this edition grants no real-time scheduling
privileges to any container, so Nav2's upstream default would fail at startup.
The file also carries no `map_saver`, `route_server`, `velocity_smoother` or
`collision_monitor` blocks -- none of those nodes is launched here. `map_saver`
in particular now lives in `bot_localization`'s `rtab_manager.launch.py`.


### Camera configuration

Tita cameras are identified by **serial number only** — there is no per-package camera config file and no camera model to pick. The `realsense2_camera` driver auto-detects the RealSense model (D435, D455, …) from the connected device.

**Serial numbers** live in the workspace-level [`robot_config.yaml`](../../robot_config.yaml), under `camera_serial_number`:

```yaml
robot_configuration:
  camera_serial_number:
    front: '123456789012'   # front RealSense serial ('' = no front camera)
    back: '210987654321'    # rear RealSense serial ('' = no rear camera)
```

A camera is launched only if its serial is present: two serials → both cameras, one → that camera only, none → no camera. Keep the serials quoted (`realsense2_camera` rejects integer serials). Find them with `rs-enumerate-devices`.

**Camera TFs** (mounting position/orientation) are fixed joints in [`xacro/description.xacro`](xacro/description.xacro), parented to `botbrain_case` and published by `robot_state_publisher`:

| Joint | Child link | Origin `xyz` | Origin `rpy` |
|---|---|---|---|
| `front_camera_joint` | `front_camera_link` | `0.0758 0.0175 0.035` | `0 0 0` |
| `back_camera_joint` | `back_camera_link` | `-0.0758 -0.0175 0.035` | `0 0 3.14159` |

## Robot Description Files

### XACRO Files

Located in [xacro/](xacro/) directory:

- **robot.xacro**: Main Tita robot description including body and leg assemblies
- **[component].xacro**: Additional XACRO components for legs, sensors, etc.

### Meshes

Located in [meshes/](meshes/) directory:

Visual and collision meshes for Tita robot visualization in RViz and collision detection in Nav2.

## Transforms (TF)

### TF Broadcasters

`robot_node` broadcasts a transform per incoming Tita odometry message:

| Parent Frame | Child Frame | Source | Rate |
|--------------|-------------|--------|------|
| `{prefix}odom` | `{prefix}base_link` | Tita odometry | rate of the Tita's own odometry |

Complete robot kinematic tree is published by `robot_state_publisher`, launched from this package's `robot_interface.launch.py` using the model in `xacro/`.

## Integration with BotBrain System

### Automatic Loading

This package is automatically loaded by `bot_bringup` when configured:

```yaml
# robot_config.yaml
robot_configuration:
  robot_model: "tita"  # Triggers tita_pkg loading
```

The bringup system:
1. Reads `robot_model: "tita"`
2. Constructs package name: `tita_pkg`
3. Includes `tita_pkg/launch/robot_interface.launch.py`
4. Loads description from `tita_pkg/xacro/robot.xacro`

### Topic Bridging Architecture

The package implements a bidirectional topic bridge:

**Sensor Data Flow** (Tita → BotBrain):
```
Tita Internal Topic → robot_node → BotBrain Topic
/{tita_namespace}/chassis/odometry → [bridge] → /odom
/{tita_namespace}/imu_sensor_broadcaster → [bridge] → /imu/data
/{tita_namespace}/perception/camera/point_cloud → [bridge] → /pointcloud
/{tita_namespace}/perception/camera/image/raw → [bridge] → /camera/image
```

**Command Flow** (BotBrain → Tita):
```
BotBrain Topic → robot_node → Tita Internal Topic
/cmd_vel_out → [bridge] → /{tita_namespace}/command/user/command
```

### Required Dependencies

**System Dependencies**:
- Network connectivity to Tita robot (Ethernet or WiFi)
- Proper ROS 2 domain configuration

**ROS 2 Package Dependencies**:
- `rclcpp` / `rclpy`
- `geometry_msgs`
- `sensor_msgs`
- `nav_msgs`
- `std_msgs`
- `bot_custom_interfaces`
- `tita_locomotion_interfaces`
- `rcl_interfaces`
- `tf2_ros`

### Topic Integration

**Publishes to BotBrain System**:
- Sensor topics → Used by `bot_localization`, `bot_navigation`
- Joint states → Used by `robot_state_publisher`

**Subscribes from BotBrain System**:
- `cmd_vel_out` from `bot_bringup` (twist_mux output)

## Usage

### Standalone Testing

Test Tita interface without full system:

```bash
# Source workspace
source install/setup.bash

# Launch Tita interface only
ros2 launch tita_pkg robot_interface.launch.py

# In another terminal, check nodes
ros2 node list

# Expected output:
# /robot_state_publisher
# /robot_node
```

## Directory Structure

```
tita_pkg/
├── launch/
│   └── robot_interface.launch.py     # Main hardware interface launcher
│
├── scripts/
│   └── robot_node.py                 # Bridge + command forwarder (lifecycle node)
│
├── config/
│   └── nav2_params.yaml              # Navigation parameters for Tita
│
├── xacro/
│   └── [XACRO files]                 # Robot description files
│
├── meshes/
│   └── [mesh files]                  # 3D visualization meshes
│
├── maps/
│   └── [map files]                   # RTAB-Map databases + their .pgm/.yaml pairs
│
├── tita_setup.bash                   # Environment setup script
├── CMakeLists.txt                    # Build configuration
├── package.xml                       # Package manifest
└── README.md                         # This file
```

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
