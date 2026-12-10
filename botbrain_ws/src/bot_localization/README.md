<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/navigation.png" alt="" width="48" align="absmiddle"> bot_localization</h1>

<p align="center"><b>Visual SLAM & Localization System</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

Visual SLAM and localization package for autonomous robot navigation. It provides RTAB-Map based localization using one or two Intel RealSense cameras, or 3D LiDAR (G1), together with a lightweight C++ image-compression node and a lifecycle manager that switches between mapping and localization modes and manages map databases.

## Purpose

The `bot_localization` package is the core localization system for the BotBrain platform. It manages:

- Visual SLAM (Simultaneous Localization and Mapping) with RTAB-Map
- Single/dual RealSense cameras or 3D LiDAR (G1) input
- Mapping and localization mode switching, plus map database management
- The `map → odom → base_link` transform chain
- 2D occupancy grid generation for navigation
- Ownership of the `/map` topic — serving a saved map during localization, relaying rtabmap's live grid while mapping, and saving edited maps back to disk
- JPEG compression of camera streams for bandwidth-efficient streaming

> ℹ️ **Note**
>
> All nodes run in the **root namespace** (no `robot_name`/`prefix`). Topics, services and TF frames are published without a namespace prefix.

## System Architecture

### Localization Pipeline

1. **Sensor data**: RealSense camera(s) provide RGB-D, or the LiDAR provides a point cloud (G1)
2. **Synchronization**: for dual cameras, `rgbd_sync` synchronizes each RGB-D pair
3. **SLAM processing**: RTAB-Map processes visual features (or LiDAR scans) against the loaded map
4. **Pose estimation**: the robot pose is estimated in the `map` frame
5. **Transform publishing**: RTAB-Map publishes `map → odom`; `map_odom_node` republishes the `map → base_link` pose as a `PoseStamped`

### Coordinate Frames

- **map** — global map frame
- **odom** — odometry frame
- **base_link** — robot base frame
- **front_camera_link / back_camera_link** — camera frames (camera-based robots)

### Data Flow

```
RealSense / LiDAR → (rgbd_sync) → RTAB-Map → pose estimation → map→odom TF + map_odom pose
```

### Who publishes `/map`

Navigation and the dashboard both expect a single, latched `/map`. Which node
provides it depends on what the robot is doing, and `rtab_manager` does the
switching:

| Mode | `/map` comes from | What happens to the other |
|---|---|---|
| **Localization** | nav2 `map_server`, serving the saved `<stem>.pgm` / `<stem>.yaml` | rtabmap keeps its own grid on `/rtabmap/map` |
| **Mapping** | `MapRelay`, republishing `/rtabmap/map` onto `/map` | `map_server` is deactivated so there is only ever one publisher |

RTAB-Map no longer publishes `/map` itself — all three `rtabmap_*.launch.py`
files remap `map` → `/rtabmap/map`, which is what frees `/map` for the static
server. The relay republishes with `TRANSIENT_LOCAL` durability so a dashboard
that connects mid-session still receives the last grid.

Two seconds after activation a one-shot timer picks the right source for the
current mode. If no `.pgm`/`.yaml` exists yet — a fresh robot that has never
saved a map — it falls back to the relay and logs a warning, so `/map` is never
simply absent. Calling `generate_local_map` (or saving a database) produces the
missing files.

Maps are kept **flat**: `maps/<stem>.db` sits next to `maps/<stem>.yaml` and
`maps/<stem>.pgm`.

**Editing a map from the dashboard** uses this same machinery: the browser learns
the active map from `get_current_database` (`map_server`'s `yaml_filename` is only
set at boot and is used just to find the `maps/` folder), refuses to save if the
active map changed since it was loaded on screen, publishes the edited grid on `/edited_map`, calls `map_saver/save_map` to
write it over those files, then `map_server/load_map` to serve the result
immediately. A rolling `<stem>_backup.pgm`/`.yaml` is written before each
overwrite.

## Package Files

### Launch Files

---

#### `launch/localization.launch.py`

Main entry point that brings up the complete localization system. It includes the following sub-launch files **in order**:

1. **realsense.launch.py** — camera drivers, depth-to-laserscan, and compression
2. **rtabmap.launch.py** — RTAB-Map SLAM (selects the right configuration)
3. **rtab_manager.launch.py** — RTAB-Map lifecycle/database manager, plus the nav2 `map_server` and `map_saver` that back `/map`
4. **map_odom.launch.py** — map-to-base_link pose publisher

**Arguments**: none — configuration is read from the workspace `robot_config.yaml`.

```bash
ros2 launch bot_localization localization.launch.py
```

---

#### `launch/realsense.launch.py`

Dynamically launches the Intel RealSense camera stack based on the serials in `robot_config.yaml`.

**What gets launched** (a side is launched only if its serial is present under `camera_serial_number`):

- **RealSense camera** (`LifecycleNode`, executable `realsense2_camera_node`) — node names `front_camera` / `back_camera`. The model (D435, D455, …) is auto-detected from the connected device; no model is configured.
- **Depth-to-laserscan** (`depthimage_to_laserscan_node`) — `depthimage_to_laserscan_front` / `depthimage_to_laserscan_back`, converts depth to a 2D `LaserScan`

**Plus one compression node**:

- **realsense_compressed_node** (`LifecycleNode`, C++ executable `compressed_realsense_node`) — JPEG-compresses the color streams (see C++ source below)

All nodes run with an empty namespace. Camera **TFs are not published here** — they are fixed joints in each robot's description (`{robot_model}_pkg` xacro/urdf) and published by `robot_state_publisher`.

**Serials come from `robot_config.yaml`**:

```yaml
robot_configuration:
  camera_serial_number:
    front: '123456789012'   # '' = no front camera
    back: '210987654321'    # '' = no rear camera
```

---

#### `launch/rtabmap.launch.py`

Selector launch file that includes the correct RTAB-Map configuration based on the robot/sensors.

**Selection logic** (read from `robot_config.yaml`):

1. **`robot_model == "g1"`** → includes `rtabmap_lidar.launch.py` (3D LiDAR SLAM)
2. **1 camera** (front or back) → includes `rtabmap_single_camera.launch.py`
3. **2 cameras** (front and back) → includes `rtabmap_double_camera.launch.py`

It also reads `default_map` from `robot_config.yaml` and builds the database path:
`{workspace}/src/{robot_model}_pkg/maps/{default_map}`. If that file no longer exists
(the default map was deleted), it falls back to `dummy.db`, the empty placeholder
rtabmap creates on the first boot.

---

#### `launch/rtabmap_single_camera.launch.py`

RTAB-Map (`rtabmap_slam/rtabmap`, node `rtabmap`) configured for a single RGB-D camera.

- **Subscribes** (via remap): `front_camera/color/image_raw`, `front_camera/aligned_depth_to_color/image_raw`, `front_camera/color/camera_info`, `odom`
- **Publishes** (via remap): its occupancy grid on `/rtabmap/map`, not `/map` — see [Who publishes `/map`](#who-publishes-map)
- **Key params**: `subscribe_depth: True`, `subscribe_rgb: True`, `approx_sync: True`, localization mode (`Mem/IncrementalMemory: False`, `Mem/InitWMWithAllNodes: True`)
- **Frames**: `frame_id: base_link`, `map_frame_id: map`, `odom_frame_id: odom`

---

#### `launch/rtabmap_double_camera.launch.py`

RTAB-Map configured for two RGB-D cameras, with two `rtabmap_sync/rgbd_sync` nodes.

- **rgbd_sync_front** → publishes `rgbd_image0` (+ `rgbd_image/compressed0`)
- **rgbd_sync_back** → publishes `rgbd_image1` (+ `rgbd_image/compressed1`)
- **rtabmap**: `rgbd_cameras: 2`, `subscribe_rgbd: True`; subscribes `rgbd_image0`, `rgbd_image1`, `odom`; publishes its grid on `/rtabmap/map` (remapped)
- **Frames**: `base_link` / `map` / `odom`

---

#### `launch/rtabmap_lidar.launch.py` (G1 only)

RTAB-Map configured for 3D LiDAR SLAM.

- **lidar_deskewing** (`rtabmap_util/lidar_deskewing`): `/pointcloud` → `/pointcloud/deskewed` (motion compensation, `fixed_frame_id: odom`)
- **rtabmap**: `subscribe_scan_cloud: True` (RGB/depth disabled); subscribes `scan_cloud` → `/pointcloud/deskewed`, `odom` → `/odom`, `imu` → `/imu/data`; publishes its grid on `/rtabmap/map` (remapped)
- **Key params**: ICP registration (`Icp/VoxelSize: 0.1`, `Icp/Strategy: 1`), localization mode

---

#### `launch/rtab_manager.launch.py`

Launches the RTAB-Map lifecycle/database manager **and the two nav2 nodes that own the static map**.

- **rtab_manager** (`LifecycleNode`, executable `rtab_manager.py`)
  - **Parameters passed**: `robot_model` and `serial_number` — both read from `robot_config.yaml`
- **map_saver** (`LifecycleNode`, `nav2_map_server/map_saver_server`) — **autostarted**. Exposes `map_saver/save_map` so any `OccupancyGrid` can be written out as `.pgm` + `.yaml`: rtabmap's grid (`generate_local_map`) or the grid the dashboard's map editor publishes.
  - `save_map_timeout: 10.0`, `free_thresh_default: 0.1`, `occupied_thresh_default: 0.65`, `map_subscribe_transient_local: True` (every grid it reads is latched, so this one is required)
- **map_server** (`LifecycleNode`, `nav2_map_server/map_server`) — **deliberately not autostarted**, and deliberately absent from `bot_state_machine`'s `config/navigation.json`. `rtab_manager` owns its lifecycle: it activates it for localization and deactivates it while mapping. See [Who publishes `/map`](#who-publishes-map).
  - `yaml_filename` (derived from `default_map`), `topic_name: 'map'`, `frame_id: 'map'`

> ℹ️ **Note**
>
> `free_thresh` is `0.1` rather than nav2's usual default on purpose. Unknown cells are stored as grey 205, an occupancy ratio of ~0.196; a `free_thresh` at or above that makes every unknown cell reload as **free**, and the planner would happily route through never-seen space.

---

#### `launch/map_odom.launch.py`

Launches the pose publisher.

- **map_odom_node** (`LifecycleNode`, executable `map_odom.py`) — reads the `map → base_link` TF and republishes it as a `PoseStamped` on `map_odom` at 10 Hz. It does **not** publish any TF.

### Scripts

#### `scripts/rtab_manager.py`

Lifecycle node that controls RTAB-Map operation modes, manages map databases, and
decides which node publishes `/map`.

Besides its own services it acts as a client of `map_saver` and `map_server`
(`save_map`, `load_map`, `get_state`/`change_state`, `set_parameters`), and it
publishes `/map` directly through `MapRelay` while mapping.

**Services** (all from `bot_custom_interfaces`, except where noted):

| Service | Type | Purpose |
|---|---|---|
| `set_localization` | `SetLocalization` | Switch RTAB-Map to localization mode |
| `set_mapping` | `SetMapping` | Switch to mapping mode (optionally clear the DB) |
| `save_database` | `SaveDatabase` | Save the current map database |
| `load_database` | `LoadDB` | Load a map database (optionally clear) |
| `list_db_files` | `ListDbFiles` | List available `.db` files (except the `dummy.db` placeholder) |
| `delete_database` | `DeleteDB` | Delete a database file |
| `set_default_map` | `SetDefaultMap` | Set the default map in `robot_config.yaml` |
| `get_current_database` | `std_srvs/Trigger` | Report the currently loaded database |
| `analyze_map` | `AnalyzeMap` | Inspect a `.db` without loading it; returns a JSON report |
| `generate_local_map` | `std_srvs/Trigger` | Write rtabmap's current grid out as `<stem>.pgm` + `<stem>.yaml` |
| `update_map_server` | `std_srvs/Trigger` | Reload `<stem>.yaml` into `map_server` so `/map` serves what is on disk. Refused while mapping |

**Parameters**:

| Parameter | Default | Description |
|---|---|---|
| `robot_model` | `""` | Robot model (used to resolve the maps directory) |
| `serial_number` | `""` | Robot serial number; resolved into `brain_id` (see below) |
| `service_timeout_sec` | `60.0` | Timeout when calling RTAB-Map services |
| `map_topic` | `/map` | Topic the static map / relay publishes on |
| `rtabmap_map_topic` | `/rtabmap/map` | Topic the relay reads rtabmap's grid from |

**`brain_id` / `serial_number`**: on configure, the node resolves `brain_id` from the `serial_number` parameter, falling back to `'unknown'` when no serial is set:

```python
serial_number = self.get_parameter('serial_number').value or ''
self.brain_id = serial_number if serial_number else 'unknown'
```

> ℹ️ **Note**
>
> In the open-source version `brain_id` is only resolved and logged. There is **no connection to any sync script** — map synchronization with a cloud backend stays outside the open-source edition. Map *editing*, on the other hand, is fully local: it happens over ROS services against `map_server`/`map_saver` and never leaves the robot.

#### `scripts/utils/`

Helper modules imported by `rtab_manager.py` (installed to `lib/bot_localization`, imported as `from utils.<module> import ...`). They keep the map plumbing out of the node itself:

- **`map_server_control.py`** — `MapServerController`, which drives the nav2 `map_server` lifecycle from `rtab_manager`: `activate_with_map()`, `deactivate()`, `load_map()`, `set_yaml()`. It never runs a *cleanup* transition, only ACTIVE ↔ INACTIVE — cleanup would discard `yaml_filename` and force a full reconfigure on every return to localization.
- **`map_relay.py`** — `MapRelay`, a `/rtabmap/map` → `/map` republisher with `TRANSIENT_LOCAL` durability, used while mapping.
- **`map_analysis.py`** — read-only inspection of an RTAB-Map `.db` behind the `analyze_map` service. Reports node and session counts, links broken down by type, loop closures and the loop-closure ratio, trajectory length and extent, and a heuristic quality score with the reasons behind it — useful for telling a map that will relocalize from one that merely looks complete.

#### `scripts/map_odom.py`

Lifecycle node (`map_odom_node`) that listens to the `map → base_link` transform and publishes it as a `geometry_msgs/PoseStamped` on `map_odom` at 10 Hz. Useful for monitoring the robot's pose in the map frame. It does not publish TF.

### C++ Source

#### `src/compressed_realsense.cpp`, `src/compressed_realsense_node.cpp`, `include/bot_localization/compressed_realsense.hpp`

The RealSense compression node was **rewritten from Python to C++** for performance. It is a `LifecycleNode` (executable `compressed_realsense_node`, node name `realsense_compressed_node`) that JPEG-compresses the color streams.

- **Subscribes**: `front_camera/color/image_raw`, `/back_camera/color/image_raw` (`sensor_msgs/Image`)
- **Publishes**: `compressed_camera`, `compressed_back_camera` (`sensor_msgs/CompressedImage`)
- **Parameter**: `jpeg_quality` (int, default `20`, clamped to `[0, 100]`)

## Configuration

The package reads the workspace-level `robot_config.yaml`:

```yaml
robot_configuration:
  robot_model: "go2"        # Robot model (selects the *_pkg and SLAM config)
  serial_number: ""         # Robot serial → brain_id (fallback "unknown" when empty)
  default_map: "dummy.db"   # Map database file under {robot_model}_pkg/maps/
  camera_serial_number:     # RealSense serials ('' = no camera on that side)
    front: '123456789012'
    back: '210987654321'
```

Camera **serials** come from `camera_serial_number` in `robot_config.yaml` (a camera is launched only if its serial is present). Camera **mounting TFs** are fixed joints in each robot's description (`{robot_model}_pkg` xacro/urdf), published by `robot_state_publisher`.

## Topics

### Published
- `/map` (`OccupancyGrid`, latched) — the map navigation and the dashboard consume. Served by `map_server` during localization, by `MapRelay` during mapping
- `/rtabmap/map` (`OccupancyGrid`) — rtabmap's own live grid (remapped away from `/map`)
- `map_odom` (`PoseStamped`) — robot pose in the map frame (`map_odom_node`)
- `compressed_camera` / `compressed_back_camera` (`CompressedImage`) — JPEG color streams
- `rgbd_image0` / `rgbd_image1` (+ `rgbd_image/compressed0|1`) — synchronized RGB-D (dual camera)
- Other RTAB-Map outputs such as `rtabmap/cloud_map` (`PointCloud2`), `rtabmap/localization_pose` (`PoseStamped`), `rtabmap/mapData` (`MapData`)
- `/tf` — `map → odom` transform (published by RTAB-Map)

### Subscribed
- `/edited_map` (`OccupancyGrid`) — read by `map_saver` when the dashboard saves an edited map
- `front_camera/color/image_raw`, `front_camera/aligned_depth_to_color/image_raw`, `front_camera/color/camera_info`
- `back_camera/...` (dual camera)
- `odom`, `imu/data`
- `/pointcloud` (LiDAR / G1)

## Interfaces (`bot_custom_interfaces`)

The localization services live in the shared `bot_custom_interfaces` package, under `srv/localization_srv/`.

| Service | Request | Response |
|---|---|---|
| `SetLocalization` | _(empty)_ | `bool success`, `string message` |
| `SetMapping` | `string database_path`, `bool clear_db` | `bool success`, `string message` |
| `SaveDatabase` | _(empty)_ | `bool success`, `string message` |
| `LoadDB` | `string database_path`, `bool clear_db` | `bool success`, `string message` |
| `ListDbFiles` | _(empty)_ | `bool success`, `string message`, `string[] db_files` |
| `DeleteDB` | `string database_path` | `bool success`, `string message` |
| `SetDefaultMap` | `string map_name` | `bool success`, `string message` |
| `AnalyzeMap` | `string database_path` | `bool success`, `string message`, `string data` (JSON report) |

## Mapping & Localization Workflow

### Create a new map

```bash
ros2 launch bot_localization localization.launch.py

# Enter mapping mode on a new database (a missing file is created; clear_db=true starts it empty)
ros2 service call /set_mapping bot_custom_interfaces/srv/SetMapping "{database_path: 'new_map.db', clear_db: true}"

# ... drive the robot through the environment ...

# Save and switch back to localization
ros2 service call /save_database bot_custom_interfaces/srv/SaveDatabase "{}"
ros2 service call /set_localization bot_custom_interfaces/srv/SetLocalization "{}"
```

`save_database` writes three files, not one: the `.db` RTAB-Map localizes
against, plus the `<stem>.pgm` / `<stem>.yaml` pair that `map_server` serves on
`/map`. It also hands `/map` back from the relay to `map_server`.

### Resume mapping on an existing map

```bash
# clear_db false: keep everything already in the database and add to it
ros2 service call /set_mapping bot_custom_interfaces/srv/SetMapping \
  "{database_path: 'office.db', clear_db: false}"
```

Asking for the database that is **already loaded** with `clear_db: false` skips
the reload entirely. Reloading would reset `map → odom` and throw away the
current localization, so the robot would start adding to the map from a pose it
no longer knows.

### Use an existing map for localization

```bash
ros2 launch bot_localization localization.launch.py
# The node loads the default map and localizes automatically using visual/LiDAR features.
```

### Inspect a map before trusting it

```bash
ros2 service call /analyze_map bot_custom_interfaces/srv/AnalyzeMap \
  "{database_path: 'office.db'}"
```

Returns a JSON report with node and link counts, loop closures and a quality
score. A map with few loop closures tends to look fine and still fail to
relocalize.

## Building & Running

```bash
# Build the workspace package
docker compose up builder_base

# Run the localization stack
docker compose up -d localization
```

## Contributing

### Development Workflow

1. **Create a feature branch** from `dev`:
   ```bash
   git checkout dev
   git pull origin dev
   git checkout -b feature/my_new_localization_feature
   ```
2. **Make changes** following ROS 2 best practices (proper lifecycle management, naming conventions, parameter declarations, camera/sensor compatibility).
3. **Test in the Docker environment**:
   ```bash
   docker compose up builder_base
   docker compose up -d localization
   ```
4. **Update documentation** (this README) when adding functionality.
5. **Submit a pull request** to the `dev` branch.

## Directory Structure

```
bot_localization/                             # Localization package
├── bot_localization/                         # Internal Python module
│   └── __init__.py
├── include/bot_localization/                 # Header files (C++)
│   └── compressed_realsense.hpp              # RealSense image compressor header
├── launch/                                   # Launch files
│   ├── localization.launch.py                # Main localization system launch file
│   ├── map_odom.launch.py                    # Map odometry publisher launch file
│   ├── realsense.launch.py                   # Camera drivers and processing launch file
│   ├── rtab_manager.launch.py                # RTAB-Map manager launch file
│   ├── rtabmap_double_camera.launch.py       # RTAB-Map dual camera configuration
│   ├── rtabmap_lidar.launch.py               # RTAB-Map LiDAR configuration
│   ├── rtabmap_single_camera.launch.py       # RTAB-Map single camera configuration
│   └── rtabmap.launch.py                     # Generic/selector RTAB-Map launch file
├── scripts/                                  # Executables / Python nodes
│   ├── map_odom.py                           # Pose transform publisher node
│   ├── rtab_manager.py                       # RTAB-Map lifecycle manager node
│   └── utils/                                # Helper modules (not nodes)
│       ├── map_analysis.py                   # Read-only .db inspection (analyze_map)
│       ├── map_relay.py                      # /rtabmap/map -> /map republisher
│       └── map_server_control.py             # Drives the nav2 map_server lifecycle
├── src/                                      # Source code (C++)
│   ├── compressed_realsense_node.cpp         # Compression node executable wrapper
│   └── compressed_realsense.cpp              # RealSense compressor implementation
├── CMakeLists.txt                            # Package build configuration
├── package.xml                               # Package manifest
└── README.md                                 # This file
```

> ℹ️ **Note**
>
> The service interfaces (`SetLocalization`, `SetMapping`, `LoadDB`, `SaveDatabase`, `ListDbFiles`, `DeleteDB`, `SetDefaultMap`, `AnalyzeMap`) live in the shared **`bot_custom_interfaces`** package (`srv/localization_srv/`), so `bot_custom_interfaces` must be built before `bot_localization`.
>
> This package also depends on **`nav2_map_server`** at runtime (`<exec_depend>`): `rtab_manager.launch.py` launches its `map_server` and `map_saver_server` executables. Install it with `rosdep`, or the launch will come up without a `/map`.

---

> ℹ️ **Note**
>
> This package requires Intel RealSense cameras (or a 3D LiDAR for the G1) and sufficient computational resources for real-time SLAM. Make sure the sensors are properly connected and calibrated before deployment.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>