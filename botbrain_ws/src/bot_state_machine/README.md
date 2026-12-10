<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/orchestration.png" alt="" width="48" align="absmiddle"> bot_state_machine</h1>

<p align="center"><b>Lifecycle coordination layer for ROS 2 nodes in the BotBot stack</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

`bot_state_machine` keeps the platform’s lifecycle nodes synchronized: it parses the node graph, applies configure/activate/deactivate transitions in the proper order, exposes a high-level command service, monitors transition events, and automatically falls back between autonomous and teleop modes when navigation nodes misbehave.

## Package Purpose

This package glues the rest of the system together by:

- **Coordinated Bringup/Shutdown** – Drives every node through the ROS 2 lifecycle in dependency order (CORE → NAVIGATION → accessories, etc.).
- **Dependency Management** – Recursively validates dependencies/dependents before toggling a node.
- **Event Monitoring** – Subscribes to lifecycle transition events and reacts to unexpected UNCONFIGURED/ACTIVE changes.
- **Command Interface** – Offers a `StateMachine` service to trigger activation, deactivation, or restart for any managed node.
- **Status Aggregation** – Publishes `bot_custom_interfaces/msg/StatusArray` with the lifecycle state, priority, and health of every node.
- **Mode Arbitration** – Maintains BRINGUP / AUTONOMOUS / TELEOP / BRINGDOWN / RESTARTING states, switching modes based on navigation health.

---

## Core Components

### `LifecycleManager`

- Loads JSON node descriptions (per class) and converts them into `NodeProfile` entries.
- Creates lifecycle clients (`/get_state`, `/change_state`) for every managed node.
- Publishes `StatusArray` and exposes `bot_custom_interfaces/srv/StateMachine`.
- Routes lifecycle transition events to the controller and clears stale events.
- Periodically invokes `update_callback`, `publish_callback`, and `event_callback`.

### `StateController`

Finite-state machine: 

- States: `BRINGUP`, `AUTONOMOUS`, `TELEOP`, `BRINGDOWN`, `IDLE`, `ERROR`, `RESTARTING`.
- Performs dependency checks, activation/deactivation, and restart logic.
- Maintains event queues, protected node sets, and command processing.
- Handles navigation fallbacks: if any NAVIGATION node fails activation, all NAV nodes are deactivated and the controller transitions to TELEOP.

### `GraphNode`

- Lightweight helper that parses the class-specific JSON manifests.
- Converts entries into `NodeProfile` objects and builds dependency/dependent lists.
- Sorts nodes by class and priority to guarantee deterministic bringup/bringdown ordering.

| File | Description |
|------|-------------|
| `core.json` | Core services |
| `navigation.json` | Nav2 stack, localization, planners |
| `camera.json` | RealSense / perception nodes |
| `accessories.json` | Miscellaneous utilities |
| `ia_stack.json` | AI/ML components |

> ℹ️ **Note**
>
> Two nodes are deliberately **not** managed here, even though they run inside
> the localization stack. `map_server`'s lifecycle belongs to `rtab_manager`,
> which activates it for localization and deactivates it while mapping so that
> only one node ever publishes `/map`; and `map_saver` is autostarted by
> `rtab_manager.launch.py`. Adding either to `navigation.json` would put the
> state machine and `rtab_manager` in a fight over the same transitions.

Each JSON entry contains the node name, display name, `classe`, startup order, description, and dependency list.

---

## Lifecycle Model

### Controller States

| State | Description |
|-------|-------------|
| `BRINGUP` | Sequentially configure and activate nodes based on class/order. |
| `AUTONOMOUS` | Navigation nodes are active; events may trigger restarts. |
| `TELEOP` | Navigation failed; system remains operational minus autonomous stack. |
| `BRINGDOWN` | Reverse-order deactivation & cleanup. |
| `IDLE` | All nodes inactive, waiting for next bringup. |
| `ERROR` | Bringdown encountered an unrecoverable failure. |
| `RESTARTING` | Controller is forcing a bringdown followed by bringup. |

---

## Launching

### `launch/state_machine.launch.py`

The launch file:

1. Starts the `state_machine_node` lifecycle node.
2. After the process appears, emits a `configure` transition.
3. When the node reaches `inactive`, automatically emits `activate`.

```bash
# From the workspace root
source install/setup.bash
ros2 launch bot_state_machine state_machine.launch.py
```

---

## Monitoring & Control

### Lifecycle Queries

```bash
# List lifecycle states for a managed node
ros2 lifecycle get /<node_name>

# Manually request a transition (advanced usage)
ros2 lifecycle set /<node_name> deactivate
```

### State Machine Service

```bash
# Restart a navigation node
ros2 service call /state_machine/command bot_custom_interfaces/srv/StateMachine \
"{node: 'bt_navigator', command: 3}"
```

### Status Topic

`/state_machine/status` publishes `bot_custom_interfaces/msg/StatusArray` containing the lifecycle state, priority, class, and diagnostic message for each node. Use `ros2 topic echo` or plug it into dashboards.

---

## Configuration Workflow

1. **Declare Nodes** – Update the JSON file that matches the node’s class (e.g., `navigation.json`).
2. **Set Dependencies** – Add `dependencies` (nodes that must be active before this node).
3. **Assign Order** – `order` controls startup order inside each class.
4. **Deploy** – Rebuild the workspace or redeploy containers; no code changes required.

The controller automatically reloads definitions on configure.

---

## Directory Structure

```
bot_state_machine/
├── config/                               # JSON node graphs grouped by class
│   ├── accessories.json                  # Accessories configuration
│   ├── camera.json                       # Camera configuration
│   ├── core.json                         # Core robot configurations
│   ├── ia_stack.json                     # AI stack configuration
│   └── navigation.json                   # Navigation configuration
├── include/                              # Header files (.hpp)
│   ├── graph_node.hpp                    # Helpers for JSON parsing
│   ├── lifecycle_manager.hpp             # Lifecycle node orchestrator
│   ├── state_controller.hpp              # FSM controller declaration
│   └── types.hpp                         # Shared enums, structs, and timeouts
├── launch/                               # Launch files
│   └── state_machine.launch.py           # Lifecycle launch + auto configure/activate
├── src/                                  # Source code (.cpp)
│   ├── graph_node.cpp                    # JSON parser implementation
│   ├── lifecycle_manager.cpp             # LifecycleNode implementation
│   ├── state_controller.cpp              # Bringup/bringdown logic + event manager
│   └── state_machine_node.cpp            # Main executable
├── CMakeLists.txt                        # CMake build configuration
├── package.xml                           # Package manifest
└── README.md                             # This file
```

---

## Usage Examples

```bash
# Start the state machine (root namespace)
ros2 launch bot_state_machine state_machine.launch.py

# Monitor status output
ros2 topic echo /state_machine/status
```

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
