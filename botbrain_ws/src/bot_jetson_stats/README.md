<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/monitoring.png" alt="" width="48" align="absmiddle"> bot_jetson_stats</h1>

<p align="center"><b>Jetson Monitoring & Wi-Fi Services (ROS 2)</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

ROS 2 package for monitoring and controlling NVIDIA Jetson hardware, plus
NetworkManager-based Wi-Fi services, for the BotBot robots. It publishes Jetson
diagnostics (CPU/GPU/memory/temperature/power/fan), exposes hardware-control
services (fan, power mode, Jetson clocks, reboot), and manages Wi-Fi
(scan/connect/forget, radio, status) with a connectivity watchdog (enabled by `stats.launch.py`).

**Original Author (jtop / jetson_stats)**: [Raffaello Bonghi](https://github.com/rbonghi/jetson_stats)
— creator of the [jetson_stats](https://github.com/rbonghi/jetson_stats) utilities
and the `jtop` library that back the monitoring node.

## Table of Contents

- [Nodes](#nodes)
- [Interfaces](#interfaces)
- [Package Structure](#package-structure)
- [Dependencies](#dependencies)
- [Build](#build)
- [Usage](#usage)
- [Configuration](#configuration)
- [Troubleshooting](#troubleshooting)
- [Acknowledgments](#acknowledgments)

## Nodes

The package ships three nodes; `stats.launch.py` starts the two lifecycle ones:

| Node | Executable | Type | Purpose |
|------|-----------|------|---------|
| `jtop_publisher` | `ros2_jtop_node.py` | Lifecycle | Jetson monitoring + hardware control |
| `wifi_services` | `wifi_services.py` | Lifecycle | Wi-Fi scan/connect/status + watchdog |
| `diagnostic_stats_printer` | `diagnostic_stats_terminal_viewer.py` | Plain | Prints the human-readable summary to the terminal |

Both lifecycle nodes run in the **root namespace** (no `robot_name` prefix).

### jtop_publisher

Reads Jetson stats through `jtop` and publishes them. Services and the timer are
created on **activate**; the `jtop` session is opened on **configure** (fails if
the board is not a Jetson or the required mounts are missing).

**Published topics**

| Topic | Type | Notes |
|-------|------|-------|
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | Full per-component diagnostics |
| `diagnostic_stats` | `std_msgs/String` | Human-readable summary (consumed by the terminal viewer) |

**Services**

| Service | Type | Purpose |
|---------|------|---------|
| `jtop/fan` | `bot_custom_interfaces/Fan` | Set fan profile (`quiet`/`cool`) and speed |
| `jtop/nvpmodel` | `bot_custom_interfaces/NVPModel` | Switch NVIDIA power mode (NVPModel) |
| `jtop/jetson_clocks` | `bot_custom_interfaces/JetsonClocks` | Enable/disable Jetson clocks |
| `jtop/reboot` | `std_srvs/Trigger` | Reboot the board (D-Bus/systemctl/loginctl, optional sysrq fallback) |

**Parameters**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `interval` | `2.0` | Publish interval (seconds) |
| `level_error` | `90` | Temperature error threshold (°C) |
| `level_warning` | `70` | Temperature warning threshold (°C) |
| `level_ok` | `20` | Temperature OK threshold (°C) |
| `use_sysrq_fallback` | `False` | Allow the unsafe `/proc/sysrq-trigger` reboot as a last resort |

> ⚠️ **Warning**
>
> **Do not lower the thermal thresholds.** An Orin idles above 60 °C and the
> SoC's own passive trip point is at 70 °C, so the earlier 40/60 pair put
> `/diagnostics` in a permanent ERROR state and drowned out real faults. 70/90
> tracks the hardware's actual trip points.

### wifi_services

Wraps `nmcli` behind ROS services. Services are created on **activate**; the
watchdog timer starts there too (`stats.launch.py` enables it).

**Services**

| Service | Type | Purpose |
|---------|------|---------|
| `available_networks` | `bot_custom_interfaces/GetAvailableNetworks` | Scan/list visible Wi-Fi networks |
| `connect_wifi` | `bot_custom_interfaces/ConnectWifi` | Connect (open / PSK / WPA2-Enterprise / saved profile) |
| `wifi_radio` | `std_srvs/SetBool` | Turn the Wi-Fi radio on/off |
| `saved_networks` | `std_srvs/Trigger` | List saved Wi-Fi profile names |
| `forget_network` | `bot_custom_interfaces/ForgetNetwork` | Delete a saved Wi-Fi profile |
| `update_network_status` | `std_srvs/Trigger` | Return the current status as JSON in `message` |

`update_network_status` returns JSON (no file is written):
```json
{"timestamp": "...", "mode": "wifi"|"none", "interface": "...", "ssid": "...", "ip": "..."}
```

**Parameters**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `wifi_interface` | `""` | Wi-Fi interface (falls back to auto-detect) |
| `default_timeout` | `30.0` | Default connect timeout (seconds) |
| `force_rescan` | `False` | Always rescan before listing networks |
| `use_sudo` | `False` | Run `nmcli` via `sudo -n` (needs passwordless sudo) |
| `watchdog_enabled` | `False` | Enable the connectivity watchdog |
| `check_interval` | `5.0` | Watchdog tick interval (seconds) |
| `wifi_ssid` | `""` | Watchdog auto-connect target SSID |
| `wifi_pass` | `""` | Password used when `wifi_ssid` has no saved profile |
| `robot_interface` | `""` | Robot Ethernet interface the watchdog keeps up |
| `robot_conn_name` | `""` | NetworkManager connection name to bring that interface up |

**Watchdog** (when `watchdog_enabled`): each tick it (1) turns the Wi-Fi radio on
if it is off, (2) brings the robot Ethernet (`robot_interface` / `robot_conn_name`)
up if it dropped, and (3) if not connected to any Wi-Fi, connects to `wifi_ssid`
when it is in range — using the saved profile if there is one, otherwise `wifi_pass`.

### diagnostic_stats_printer

Plain node that subscribes to `diagnostic_stats` and prints the human-readable
summary to the terminal.

## Interfaces

The service types are provided by **`bot_custom_interfaces`** (imported as
`from bot_custom_interfaces.srv import ...`). The `.srv` files are grouped under
`bot_custom_interfaces/srv/jetson_stats_srv/`, but the subfolder is only for
organization — the generated type stays `bot_custom_interfaces/srv/<Name>`.

| Service | Request | Response |
|---------|---------|----------|
| `Fan` | `string mode`, `int64 speed` | `string set_fan_mode`, `int64 set_fan_speed` |
| `JetsonClocks` | `bool status` | `bool done` |
| `NVPModel` | `int64 nvpmodel` | `string power_mode` |
| `GetAvailableNetworks` | `bool rescan`, `string interface` | `string table`, `string message` |
| `ConnectWifi` | `ssid`, `bssid`, `auth_type`, `psk`, `identity`, `password`, `ca_cert_path`, `save_profile`, `timeout_s`, `interface` | `bool success`, `string message`, `string ip_address` |
| `ForgetNetwork` | `string ssid` | `bool success`, `string message` |

## Package Structure

```
bot_jetson_stats/
├── bot_jetson_stats/                       # Python module (diagnostic helpers)
│   ├── __init__.py
│   └── utils.py                            # DiagnosticStatus builders (cpu/gpu/ram/…)
├── launch/
│   └── stats.launch.py                     # Launches the two lifecycle nodes
├── scripts/                                # Installed executables
│   ├── ros2_jtop_node.py                   # jtop_publisher lifecycle node
│   ├── wifi_services.py                    # wifi_services lifecycle node
│   ├── diagnostic_stats_terminal_viewer.py # Terminal viewer
│   └── utils/
│       └── wifi_utils.py                   # nmcli helpers (no ROS deps)
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Dependencies

**ROS 2**: `rclpy`, `diagnostic_msgs`, `std_msgs`, `std_srvs`, `bot_custom_interfaces`.

**System**:
- [`jtop`](https://github.com/rbonghi/jetson_stats) — Jetson monitoring library (`sudo pip3 install jetson-stats`)
- **NetworkManager** (`nmcli`) reachable over the system D-Bus, for `wifi_services`
- NVIDIA Jetson hardware (the monitoring node fails to configure otherwise)

## Build

`bot_custom_interfaces` provides the service types, so build both together:

```bash
cd ~/your_ros2_workspace
colcon build --packages-select bot_custom_interfaces bot_jetson_stats
source install/setup.bash
```

## Usage

### Launch

```bash
ros2 launch bot_jetson_stats stats.launch.py
```

This starts `jtop_publisher` and `wifi_services` (both **lifecycle** nodes, so
they come up *unconfigured*). Configuration values
(`wifi_interface`, `robot_interface`, `wifi_ssid`, `wifi_password`) are read from
the workspace `robot_config.yaml`.

### Bring the lifecycle nodes up

```bash
ros2 lifecycle set /jtop_publisher configure
ros2 lifecycle set /jtop_publisher activate
ros2 lifecycle set /wifi_services configure
ros2 lifecycle set /wifi_services activate
```

### Inspect outputs

```bash
ros2 topic echo /diagnostics          # full diagnostics
ros2 topic echo /diagnostic_stats     # human-readable summary
```

### Example service calls

```bash
# Fan: cool profile at speed 150
ros2 service call /jtop/fan bot_custom_interfaces/srv/Fan "{mode: cool, speed: 150}"

# List / connect Wi-Fi
ros2 service call /available_networks bot_custom_interfaces/srv/GetAvailableNetworks "{rescan: true}"
ros2 service call /connect_wifi bot_custom_interfaces/srv/ConnectWifi "{ssid: '<my_network>', auth_type: psk, psk: '<password>'}"

# Current network status (JSON in the response message)
ros2 service call /update_network_status std_srvs/srv/Trigger "{}"
```

## Configuration

The launch reads these keys from the workspace-root `robot_config.yaml`:

```yaml
robot_configuration:
  wifi_interface: "wlan0"   # Wi-Fi interface
  robot_interface: "eth1"      # robot Ethernet the watchdog keeps up (optional)
  wifi_ssid: "<my_network>"    # watchdog auto-connect target
  wifi_password: "********"    # password for the target SSID
```

## Troubleshooting

- **`on_configure()` fails on `jtop_publisher`** — the board is not a Jetson, or
  `jtop` cannot reach the jetson-stats service (check the install and mounts).
- **`NetworkManager not running`** on `wifi_services` configure — `nmcli` cannot
  reach NetworkManager over D-Bus. Make sure the service is up and the system bus
  is accessible (mount `/run/dbus/system_bus_socket` in containers).
- **`nmcli` permission errors** — set `use_sudo: true` (requires passwordless
  sudo for `nmcli`).
- **Reboot service does nothing** — the container needs `/run` and
  `/etc/machine-id` mounted, `pid: host`, and a polkit rule allowing `login1`
  reboot; otherwise enable `use_sysrq_fallback` (unsafe).

## Acknowledgments

- **[Raffaello Bonghi](https://github.com/rbonghi/jetson_stats)** — author of
  `jetson_stats` and the `jtop` library.
- **ROS 2 community** — framework and diagnostic message support.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
