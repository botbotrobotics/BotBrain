<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/orchestration.png" alt="" width="48" align="absmiddle"> bot_bringup</h1>

<p align="center"><b>Core system orchestration package for BotBrain robotics framework</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

The `bot_bringup` package serves as the central launch coordinator for the core robot system. It manages robot description loading, hardware interface initialization, velocity command multiplexing with priority-based arbitration, and communication interfaces.


## Package Purpose

This package is responsible for:

- **System Orchestration**: Launching all core subsystems in correct dependency order
- **Robot Interface Management**: Dynamically loading robot-specific hardware packages
- **Velocity Command Arbitration**: Priority-based multiplexing of commands from multiple sources
- **Safety Baseline**: Ensuring the robot stops when no active commands (handled per-robot in the driver; see note below)
- **Communication Bridges**: Web interface and remote control connectivity

> ℹ️ **Note**
>
> **Idle-stop safety**: `twist_mux` is purely callback-driven — when every input times out, `cmd_vel_out` simply goes silent (it does not emit zeros on its own). Rather than run a dedicated zero-velocity publisher, the `go2_pkg`, `go2w_pkg` and `tita_pkg` drivers each run a **cmd_vel watchdog** (`g1_pkg` has none): if no `cmd_vel_out` message arrives within ~0.3 s while the base is moving, the driver actively stops the base. This also covers a dead `twist_mux` or a DDS dropout, not just an idle source.

## Nodes

### twist_mux

Third-party node from `twist_mux` package that arbitrates velocity commands based on priority.

**Package**: `twist_mux`

**Description**: Multiplexes velocity commands from multiple sources (joystick, web, navigation) and forwards the highest-priority active command to the robot. Includes dead-man switch safety lock.

#### Publishers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | `geometry_msgs/Twist` | Final arbitrated velocity command sent to robot |
| `~/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Diagnostic information about active inputs |

#### Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_nav` | `geometry_msgs/Twist` | Navigation stack commands (priority: 10) |
| `cmd_vel_nipple` | `geometry_msgs/Twist` | Web interface joystick (priority: 99) |
| `cmd_vel_joy` | `geometry_msgs/Twist` | Physical joystick commands (priority: 100) |
| `dead_man_switch` | `std_msgs/Bool` | Safety lock, blocks lower-priority inputs while true (priority: 200) |


#### Parameters

| Parameter Name | Type | Default Value | Description |
|----------------|------|---------------|-------------|
| `twist_watchdog_timeout` | double | `0.5` | Global timeout (sec) for all twist inputs |

**Input Topics Configuration** (from [config/twist_mux.yaml](config/twist_mux.yaml)):

| Input Name | Topic | Priority | Timeout (s) | Description |
|------------|-------|----------|-------------|-------------|
| `navigation` | `cmd_vel_nav` | 10 | 0.2 | Autonomous navigation from Nav2 |
| `nipple` | `cmd_vel_nipple` | 99 | 0.2 | Browser-based virtual joystick |
| `joystick` | `cmd_vel_joy` | 100 | 0.2 | Physical game controller (highest) |

**Lock Topics Configuration**:

| Lock Name | Topic | Priority | Timeout (s) | Description |
|-----------|-------|----------|-------------|-------------|
| `dead_man` | `dead_man_switch` | 200 | 0.0 | Safety lock - blocks lower-priority inputs while true |

**Priority Behavior**:
- Higher priority values override lower priority commands
- Commands timeout if not received within specified duration
- Dead-man lock (priority 200) blocks lower-priority inputs while `dead_man_switch` is `true`; nothing in the stack publishes it, so by default it stays open
- When all inputs time out, `cmd_vel_out` goes silent; the cmd_vel watchdog of the Go2, Go2-W and Tita drivers then stops the base (see the idle-stop safety note above)

## Launch Files

### bringup.launch.py

Main system launcher that orchestrates all core robot components.

**Path**: [launch/bringup.launch.py](launch/bringup.launch.py)

**Description**: Launches the complete robot system including description, hardware interface, motion control, teleoperation, and web communication.

#### What Gets Launched

1. **Robot Description** (`{robot_model}_pkg`):
   - Loads robot URDF/XACRO model from robot-specific package
   - Starts `robot_state_publisher` for TF publishing
   - Configured based on `robot_model` in `robot_config.yaml`

2. **Robot Hardware Interface** (`{robot_model}_pkg`):
   - Dynamically includes robot-specific launch file
   - Example: `go2_pkg/launch/robot_interface.launch.py` for Go2
   - Launches the robot's `robot_node` hardware interface and `robot_state_publisher`

3. **Twist Multiplexer** (via `twist_mux.launch.py`):
   - Priority-based velocity command arbitration
   - Dead-man switch integration

> ℹ️ **Note**
>
> **rosbridge is not part of this launch file.** It used to be, and is now
> [`rosbridge.launch.py`](#rosbridgelaunchpy) with its own container, so a crash
> of the websocket bridge cannot take the rest of bringup down with it.

#### Launch Arguments

| Argument | Type | Default | Description |
|----------|------|---------|-------------|
| None - Configured via `robot_config.yaml` | - | - | All settings read from workspace configuration file |

#### Configuration Source

The launch file reads [robot_config.yaml](../../robot_config.yaml) from workspace root:

### rosbridge.launch.py

The WebSocket bridge the dashboard connects to. It runs in its own container
(compose service `rosbridge`) rather than inside `bringup.launch.py`, so that a
crash of the bridge cannot take the rest of the robot's bringup with it.

**Path**: [launch/rosbridge.launch.py](launch/rosbridge.launch.py)

**Description**: Includes `rosbridge_server`'s `rosbridge_websocket_launch.xml`
with `cbor_compression: 'true'` (binary payloads instead of JSON, which matters
for image and point-cloud topics) and `send_action_goals_in_new_thread: 'true'`
(each action goal runs in its own thread, so a cancel is not stuck behind a running
goal), in an empty namespace. Port 9090.

It also registers an `OnProcessExit` handler that emits `Shutdown` when **any**
of its nodes dies — `rosbridge_websocket` or `rosapi`. Without it, the container
would keep running with a half-dead bridge; with it, the container's main
process exits and Docker's `restart: always` brings it back.

#### Launch Arguments

None.

```bash
ros2 launch bot_bringup rosbridge.launch.py
```

### twist_mux.launch.py

Launches the motion control subsystem with velocity arbitration.

**Path**: [launch/twist_mux.launch.py](launch/twist_mux.launch.py)

**Description**: Starts the twist_mux node for command arbitration. Idle-stop safety is handled per-robot by the driver's cmd_vel watchdog (see the idle-stop safety note above).

#### What Gets Launched

1. **twist_mux node**:
   - Multiplexes velocity commands from multiple sources
   - Configured via `config/twist_mux.yaml`

#### Launch Arguments

| Argument | Type | Default | Description |
|----------|------|---------|-------------|
| None - Configured via files | - | - | Uses `robot_config.yaml` and `twist_mux.yaml` |

## Configuration Files

### twist_mux.yaml

Velocity command priority and timeout configuration.

**Path**: [config/twist_mux.yaml](config/twist_mux.yaml)

**Description**: Defines priority levels, timeouts, and safety locks for velocity command arbitration.


#### Priority Levels Explained

| Priority | Source | Use Case | Override Behavior |
|----------|--------|----------|-------------------|
| 10 | Navigation (Nav2) | Autonomous navigation | Overridden by manual control |
| 99 | Web Joystick | Remote manual control | Overridden only by physical joystick |
| 100 | Physical Joystick | Direct manual control | Highest command priority |
| 200 | Dead-Man Switch | Safety lock | Blocks lower-priority commands while true |

#### Timeout Behavior

- If a command source stops publishing for longer than its timeout, it becomes inactive
- The next highest-priority active source takes over
- When no source is active, `cmd_vel_out` goes silent and the cmd_vel watchdog of the Go2, Go2-W and Tita drivers stops the base
- Dead-man switch has 0.0 timeout - it never expires

## Topics

### Published Topics

| Topic | Message Type | Rate | Description |
|-------|--------------|------|-------------|
| `/cmd_vel_out` | `geometry_msgs/Twist` | Variable | Final arbitrated velocity command sent to robot hardware |
| `/twist_mux/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Diagnostic status of twist_mux inputs |

### Subscribed Topics

All velocity command inputs (subscribed by twist_mux):

| Topic | Message Type | Priority | Timeout | Description |
|-------|--------------|----------|---------|-------------|
| `/cmd_vel_joy` | `geometry_msgs/Twist` | 100 | 0.2s | Physical joystick commands |
| `/cmd_vel_nipple` | `geometry_msgs/Twist` | 99 | 0.2s | Web interface commands |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | 10 | 0.2s | Navigation stack commands |
| `/dead_man_switch` | `std_msgs/Bool` | 200 (lock) | 0.0s | Safety lock, blocks motion while true |

## Services

None - This package provides launch orchestration and does not expose services directly. Individual launched nodes (from other packages) may provide their own services.

## Transforms (TF)

This package does not directly provide TF transforms. The `robot_state_publisher` launched from the robot package (`{robot_model}_pkg`) publishes the robot's kinematic tree.

### TF Listeners

None directly, but launched nodes may listen to transforms from the robot package

### TF Broadcasters

None directly - TF broadcasting handled by `robot_state_publisher` from the robot package (`{robot_model}_pkg`)

## Integration with Other Packages

### Dependencies

| Package | Purpose |
|---------|---------|
| `{robot_model}_pkg` | Robot URDF/XACRO models and robot_state_publisher |
| `{robot_model}_pkg` | Robot-specific hardware interface (e.g., go2_pkg, tita_pkg) |
| `rosbridge_server` | WebSocket bridge for web interface |
| `twist_mux` | Velocity command multiplexing (third-party) |

### Dynamic Robot Package Loading

The bringup system dynamically loads robot packages based on configuration:

**Configuration**:
```yaml
# robot_config.yaml
robot_configuration:
  robot_model: "go2"  # Options: "go2", "go2w", "g1", "tita" or your own model (e.g. "your_robot")
```

**Loading Logic**:
1. Read `robot_model` from config
2. Construct package name: `{robot_model}_pkg`
3. Include launch file: `{robot_model}_pkg/launch/robot_interface.launch.py`

**Example**:
- `robot_model: "go2"` → Launches `go2_pkg/launch/robot_interface.launch.py`
- `robot_model: "tita"` → Launches `tita_pkg/launch/robot_interface.launch.py`

### Expected Topics from Robot Packages

Robot-specific packages must publish these topics for full integration:

| Topic | Message Type | Required | Description |
|-------|--------------|----------|-------------|
| `/odom` | `nav_msgs/Odometry` | Yes | Robot odometry for navigation |
| `imu/data` | `sensor_msgs/Imu` | Yes | IMU data for localization |
| `/joint_states` | `sensor_msgs/JointState` | Yes | Joint states for robot_state_publisher |
| `/battery` | `sensor_msgs/BatteryState` | Yes | Battery status and charge level |

And subscribe to:

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `cmd_vel_out` | `geometry_msgs/Twist` | Final velocity commands from twist_mux |


## Directory Structure

```
bot_bringup/
├── bot_bringup/                          # Python package marker
│   └── __init__.py
├── config/                               # Package configurations
│   └── twist_mux.yaml                    # Velocity command priorities and timeouts
├── include/                              # Header files (C++)
│   └── .gitkeep                          # Preserves empty folder in Git
├── launch/                               # Launch files
│   ├── bringup.launch.py                 # Main system launch file
│   ├── rosbridge.launch.py               # WebSocket bridge (own container)
│   └── twist_mux.launch.py               # Motion control subsystem launch file
├── src/                                  # Source code (C++)
│   └── .gitkeep                          # Preserves empty folder in Git
├── CMakeLists.txt                        # Build configuration
├── package.xml                           # Package manifest
└── README.md                             # This file
```

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
