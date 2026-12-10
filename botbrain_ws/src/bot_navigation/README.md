<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/navigation.png" alt="" width="48" align="absmiddle"> bot_navigation</h1>

<p align="center"><b>Autonomous Navigation Stack</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

Autonomous navigation package built on ROS 2 Navigation2 (Nav2). This package provides path planning, obstacle avoidance, and goal-directed autonomous navigation for the BotBrain robot platform.

## Purpose
The `bot_navigation` package enables autonomous robot navigation by integrating the Nav2 stack with the BotBrain system. It manages:
- Global path planning
- Local trajectory planning and obstacle avoidance
- Behavior coordination (recovery behaviors, waypoint following)
- Velocity command generation for autonomous motion
- Integration with localization and mapping systems
- Runtime utilities for interacting with Nav2 actions

## Package Files
### Launch Files
### launch/nav2.launch.py
Main Nav2 launcher that starts all componets:

**Nodes Launched:**

1. **controller_server** – Executes planned paths and generates velocity commands
2. **smoother_server** – Smooths planned paths
3. **planner_server** – Computes global paths
4. **behavior_server** – Handles recovery behaviors (backup, spin, wait)
5. **bt_navigator** – Behavior Tree–based navigation coordinator
6. **waypoint_follower** – Executes waypoint navigation

---

### launch/nav_utils.launch.py
Launches auxiliary navigation utility nodes.

**Nodes Launched:**

- **nav2_utils** – Lifecycle node providing runtime services for Nav2 interaction

---

### launch/navigation.launch.py
High-level launcher that composes the navigation stack.

**Includes:**

- nav_utils.launch.py
- nav2.launch.py

This is the recommended entry point for starting navigation.

**Usage:**

```
ros2 launch bot_navigation navigation.launch.py
```

### Navigation Utilities
### scripts/nav2_utils.py
Lifecycle node that exposes a service interface for interacting with Nav2 actions.

**Features:**

- Provides the /cancel_nav2_goal service (std_srvs/Trigger)
- Cancels active Nav2 goals for:
    - NavigateToPose
    - FollowWaypoints
- Only answers once the cancelled goals have finished, so a new goal can be sent right away. A running route is ended by the waypoint_follower itself (`stop_on_failure: true`), which avoids the Humble waypoint_follower deadlock
- Designed to run alongside Nav2 using a multi-threaded executor

**Use case examples:**

- Emergency stop or external cancellation of navigation goals
- Integration with higher-level behavior or safety systems

## Robot-Specific Configuration
Each robot package provides tuned navigation parameters:

- **go2_pkg/config/nav2_params.yaml** – Unitree Go2
- **go2w_pkg/config/nav2_params.yaml** – Unitree Go2W
- **tita_pkg/config/nav2_params.yaml** – Tita wheeled biped
- **g1_pkg/config/nav2_params.yaml** – G1 humanoid

**Parameters include:**

- Robot footprint and collision geometry
- Kinematic limits (velocity, acceleration)
- Controller tuning
- Costmap layer configuration

They carry `use_realtime_priority: false`, because this edition grants no
real-time scheduling privileges to any container.

They also carry no `map_saver`, `route_server`, `velocity_smoother` or
`collision_monitor` blocks — none of those nodes is launched. `map_saver` in
particular is configured by `bot_localization`'s `rtab_manager.launch.py`, which
owns the map-writing side of the stack.

## Integration with Robot System
### Required Components
Navigation requires the following BotBrain packages:

1. **Localization** (bot_localization) – Provides map frame and robot pose
2. **Robot description** (`{robot_model}_pkg`) – Provides the robot model and TF tree
3. **Twist Mux** (bot_bringup) – Multiplexes navigation commands with other motion sources

## Directory Structure
```
bot_navigation/
├── bot_navigation/                       # Internal Python module
│   └── __init__.py
├── launch/                               # Launch files
│   ├── nav2.launch.py                    # Main Nav2 launch file
│   ├── nav_utils.launch.py               # Nav2 utilities launch file
│   └── navigation.launch.py              # High-level navigation launch file
├── scripts/                              # Executables / Python nodes
│   └── nav2_utils.py                     # Nav2 lifecycle utility node
├── CMakeLists.txt                        # Package build configuration
├── package.xml                           # Package manifest
└── README.md                             # This file
```
---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
