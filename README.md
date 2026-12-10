<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="docs/images/brand/botbrain_logo.png" alt="BotBot" width="500">
  </a>
</p>

<p align="center">
  One System, any Robot.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Next.js-15-black?logo=next.js" alt="Next.js 15">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Jetson-76B900?logo=nvidia" alt="Jetson">
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-Website-000?logo=vercel&logoColor=white" alt="Website"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/-Discord-5865F2?logo=discord&logoColor=white" alt="Discord"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<p align="center">
  <a href="README.md"><img src="https://img.shields.io/badge/🇺🇸_English-green" alt="English"></a>
  <a href="docs/i18n/README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="docs/i18n/README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="docs/i18n/README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-blue" alt="中文"></a>
  <a href="docs/i18n/README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

# BotBrain Open Source (BBOSS) <img src="docs/images/brand/bot_eyes.png" alt="🤖" width="50" style="vertical-align: middle;">

BotBrain is an open source brain for robots: modular software and hardware that, mounted on an NVIDIA Jetson, let you teleoperate, map, navigate autonomously, detect objects with YOLO and monitor legged or wheeled ROS 2 robots, all from a web dashboard. Everything runs on the robot itself, with no cloud dependency, and the 3D printable enclosure and mounts let you install BotBrain on your robot hassle-free.

- **Supported robots:** Unitree Go2 and Go2-W, Unitree G1 and DirectDrive Tita, or any ROS 2 Humble robot with its [own package](botbrain_ws/README.md#creating-a-custom-robot-package)
- **Reference hardware:** NVIDIA Jetson Orin Nano with JetPack 6.2 (also compatible with Orin AGX) and two Intel RealSense D435i cameras



<h2 align="center">✨ Features at a Glance</h2>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/gifs/dashboard_fleet.gif" alt="Dashboard & Fleet Control" width="400"><br>
      <h3>Dashboard & Fleet Control</h3>
      <p>Dashboard with fleet status, usage stats and shortcuts to the other sections; in Fleet, connect, switch and add robots</p>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/gifs/cockpit.gif" alt="CockPit" width="400"><br>
      <h3>CockPit</h3>
      <p>Ready-made control page with front and back cameras (2D, depth and 3D), 3D model, map and navigation, plus quick controls</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/gifs/my_ui.gif" alt="My UI" width="400"><br>
      <h3>My UI</h3>
      <p>Build your own dashboard with camera, map, 3D model, joystick, button and robot data widgets, dragging and resizing them freely</p>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/gifs/waypoints.gif" alt="Waypoints" width="400"><br>
      <h3>Waypoints</h3>
      <p>Create routes by clicking on the map for the robot to follow autonomously, plus saved places and paths</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/gifs/botbrain.gif" alt="BotBrain Monitor" width="400"><br>
      <h3>BotBrain Monitor</h3>
      <p>Keep an eye on the Jetson: CPU/GPU/RAM, temperature, power and storage, the state machine nodes with diagnostics, and the Wi-Fi connection</p>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/gifs/settings.gif" alt="Settings" width="400"><br>
      <h3>Settings</h3>
      <p>Pick the language, theme color and speed profile, and set up the AI and the gamepad mapping</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="hardware/images/assembly.gif" alt="BotBrain Assembly" width="600"><br>
  <h3 align="center">Open Source Hardware</h3>
  <p>Quick to 3D print, easy to build, and designed to snap onto any robot.
  Get your robot running with BotBrain in less than 30 minutes.</p>
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-Hardware%20assembly%20guide-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="Watch the BotBrain hardware assembly guide"></a>
</p>


## Complete Feature List

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">Multi-Robot Support</h3>
      <ul>
        <li><b>Unitree Go2 &amp; Go2-W</b> - Quadruped robots with full hardware interface and control</li>
        <li><b>Unitree G1</b> - Humanoid with locomotion control and FSM transitions</li>
        <li><b>DirectDrive Tita</b> - Wheeled biped with full control</li>
        <li><b>Custom robots</b> - Extensible framework for adding any ROS2-compatible platform</li>
        <li><b>Legged &amp; wheeled</b> - Architecture supports both locomotion types</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/hardware.png" alt="" width="56"></p>
      <h3 align="center">Hardware &amp; Sensors</h3>
      <ul>
        <li><b>3D printable enclosure</b> - Snap-fit design with robot-specific mounting adapters (Go2, G1 and Direct drive Tita)</li>
        <li><b>Intel RealSense D435i</b> - Dual camera support for viewing and SLAM/Navigation</li>
        <li><b>IMU &amp; odometry</b> - Real-time pose estimation from all supported platforms</li>
        <li><b>Battery monitoring</b> - Charge, voltage, current and low-battery alert</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">AI &amp; Perception</h3>
      <ul>
        <li><b>YOLO26 object detection</b> - 80+ classes, TensorRT-optimized, real-time tracking on BotBrain</li>
        <li><b>Detection history</b> - Page with the YOLO detections and the image of each one</li>
        <li><b>AI chat agent</b> - Talk to the robot in natural language; the agent queries and commands the robot using your Anthropic, OpenAI or Gemini key</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">Autonomous Navigation</h3>
      <ul>
        <li><b>RTABMap SLAM</b> - Visual mapping with one or two RealSense D435i cameras, or with the Livox MID360 LiDAR on the G1</li>
        <li><b>Nav2 integration</b> - Path planning, dynamic obstacle avoidance, recovery behaviors</li>
        <li><b>Mission planning</b> - Create and execute multi-waypoint autonomous patrols</li>
        <li><b>Click-to-navigate</b> - Set goals directly on the map interface</li>
        <li><b>Map management</b> - Map, resume a mapping session, save, load, set the default map and the home position, and assess map quality</li>
        <li><b>Map editing</b> - Clean up a map in the browser and write it back to the robot, with a one-level backup to roll back to</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">System Orchestration</h3>
      <ul>
        <li><b>Lifecycle management</b> - Coordinated node startup/shutdown with dependency ordering</li>
        <li><b>State machine</b> - System states with automatic on/off</li>
        <li><b>Priority-based velocity control</b> - Priority-based command arbitration (gamepad &gt; virtual joystick &gt; navigation)</li>
        <li><b>Dead-man switch</b> - Software safety lock for all motion commands</li>
        <li><b>Emergency stop</b> - Comprehensive e-stop sequence</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/controls.png" alt="" width="56"></p>
      <h3 align="center">Control Interfaces</h3>
      <ul>
        <li><b>CockPit</b> - Pre-configured control page with cameras, 3D model, map and quick actions</li>
        <li><b>My UI</b> - Drag-and-drop customizable dashboard with resizable widgets</li>
        <li><b>Virtual joysticks</b> - Touch/mouse dual-stick control with velocity tuning</li>
        <li><b>Gamepad support</b> - Any browser-compatible gamepad, with customizable button and action mapping</li>
        <li><b>Keyboard control</b> - WASD controls</li>
        <li><b>Speed profiles</b> - Multiple velocity presets for different operational modes (Beginner, Normal and Insane mode)</li>
        <li><b>Robot actions</b> - Stand up/lie down, sit, gestures, lock/unlock, lights, mode transitions</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/camera.png" alt="" width="56"></p>
      <h3 align="center">Camera &amp; Video</h3>
      <ul>
        <li><b>Multi-camera streaming</b> - Dynamic discovery for front, rear and custom camera topics</li>
        <li><b>In-browser recording</b> - Record video from the cameras and save it to your downloads folder</li>
        <li><b>3D visualization</b> - URDF-based robot model with laser scan overlay and navigation path</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">System Monitoring</h3>
      <ul>
        <li><b>Jetson stats</b> - Board model, JetPack version, power mode, uptime</li>
        <li><b>CPU/GPU monitoring</b> - Per-core usage, frequency, memory, thermal throttling</li>
        <li><b>Power tracking</b> - Current and average power per rail</li>
        <li><b>Thermals &amp; fans</b> - CPU/GPU/SOC temperatures with fan status</li>
        <li><b>Storage &amp; memory</b> - Disk usage alerts, RAM/swap monitoring</li>
        <li><b>System restart</b> - Restart BotBrain from the health page</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/network.png" alt="" width="56"></p>
      <h3 align="center">Networking &amp; Fleet</h3>
      <ul>
        <li><b>Wi-Fi control panel</b> - Network scanning, switching and signal monitoring</li>
        <li><b>Connection modes</b> - Wi-Fi, 4G and hotspot, with latency measurement</li>
        <li><b>Fleet</b> - Register multiple robots, see which ones are online and switch between them</li>
        <li><b>Diagnostics</b> - Node health, error/warning logs, state machine visualization</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="docs/images/features/customization.png" alt="" width="56"></p>
      <h3 align="center">Customization &amp; UX</h3>
      <ul>
        <li><b>Light/dark themes</b> - Custom accent colors, persistent preferences</li>
        <li><b>Responsive layouts</b> - Mobile, tablet and desktop with touch support</li>
        <li><b>User profile</b> - Theme color and speed profile, saved in Supabase</li>
        <li><b>Multi-language</b> - Interface in English, Portuguese, Spanish, French and Chinese</li>
        <li><b>Audit logging</b> - Searchable event history across 10 categories with CSV export</li>
        <li><b>Activity analytics</b> - Usage heatmaps and robot utilization tracking</li>
      </ul>
    </td>
  </tr>
</table>

## Table of Contents

- [Complete Feature List](#complete-feature-list)
- [Overview](#overview)
- [Project Structure](#project-structure)
- [Requirements](#requirements)
- [Installation](#installation)
  - [Hardware Setup](#1-hardware-setup)
  - [Software Setup](#2-software-setup)
  - [After the Reboot](#3-after-the-reboot)
- [Frontend Development](#frontend-development)
- [Configuration](#configuration)
- [Development](#development)
- [Uninstalling and resetting](#uninstalling-and-resetting)
- [Custom Robots](#add-support-for-other-robots--custom-robots)
- [Troubleshooting](#troubleshooting)
- [Contributing](#contributing)
- [About BotBot](#about-botbot)
- [BotBrain Pro](#botbrain-pro)
- [Safety](#safety)
- [Third-Party Libraries](#third-party-libraries)
- [License](#license)

## Overview

BotBrain consists of three main components:

### Hardware
A 3D printable enclosure with internal mounts designed to house an NVIDIA Jetson board and two Intel RealSense D435i cameras. The modular design allows you to attach BotBrain to various robot platforms without custom fabrication.

### Frontend
A Next.js 15 web dashboard built with React 19 and TypeScript. It provides real-time robot control, camera streaming, map visualization, mission planning, system monitoring, and fleet management—all accessible from any browser on your network.

### Robot (ROS2 Workspace)
A collection of ROS2 Humble packages that handle:
- **Bringup & Orchestration** (`bot_bringup`) - System launch and coordination
- **Localization** (`bot_localization`) - RTABMap-based SLAM for mapping and positioning
- **Navigation** (`bot_navigation`) - Nav2 integration for autonomous movement
- **Perception** (`bot_yolo`) - YOLO26 object detection
- **Robot Drivers** - Platform-specific packages for Unitree Go2, Go2-W and G1, DirectDrive Tita, and custom robots

<p align="center">
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-Join%20the%20community-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Join our Discord server for discussions on BotBrain and Robotics"></a>
</p>

---

## Project Structure

```
BotBrain/
├── docker-compose.yaml # Every ROS node group + the web server
├── frontend/          # Next.js 15 web dashboard (React 19, TypeScript)
├── botbrain_ws/       # ROS 2 Humble workspace
│   ├── robot_config.yaml         # Created by the installer: robot model, interfaces, cameras, Wi-Fi
│   └── src/
│       ├── bot_bringup/          # Main launch and system orchestration
│       ├── bot_custom_interfaces/# Custom ROS 2 messages, services and actions
│       ├── bot_jetson_stats/     # Jetson hardware monitoring
│       ├── bot_localization/     # RTABMap SLAM
│       ├── bot_navigation/       # Nav2 autonomous navigation
│       ├── bot_state_machine/    # Lifecycle and state management
│       ├── bot_yolo/             # YOLO26 object detection
│       ├── g1_pkg/               # Unitree G1 support
│       ├── go2_pkg/              # Unitree Go2 support
│       ├── go2w_pkg/             # Unitree Go2W support
│       └── tita_pkg/             # DirectDrive Tita robot support
├── supabase/          # Self-hosted Supabase stack (database, storage and API)
├── utils/             # get-botbrain.sh, install.sh, link_robot.sh; systemd/ (units) and templates/ (configs)
├── hardware/          # 3D printable enclosure (STL/STEP/3MF)
└── docs/              # Documentation
```

The URDF/XACRO models live inside each robot package (`{robot_model}_pkg`),
not in a shared description package.

---

## Requirements

<table>
  <tr>
    <th>Hardware</th>
    <th>Software</th>
  </tr>
  <tr>
    <td valign="top">

| Component | Requirement |
|-----------|-------------|
| **Compute** | NVIDIA Jetson Orin Nano (also compatible with Orin AGX) |
| **Cameras** | 2x Intel RealSense D435i |
| **Robot** | ROS2 Humble robot or Unitree Go2 and Go2-W, Unitree G1, Direct Drive Tita, or [custom robot](botbrain_ws/README.md#creating-a-custom-robot-package) |
| **Network** | Ethernet or WiFi connection |

</td>
    <td valign="top">

| Component | Requirement |
|-----------|-------------|
| **OS** | JetPack 6.2 (Ubuntu 22.04) recommended |
| **Container** | Docker & Docker Compose, with the NVIDIA runtime (JetPack's NVIDIA Container Toolkit) |
| **Node.js** | v20+ (for local frontend development only) |

</td>
  </tr>
</table>

---

## Installation

BotBrain has two main components: **hardware** (3D printed enclosure and internal components) and **software** (frontend web app and ROS2 workspace).

### 1. Hardware Setup

3D print the enclosure and assemble the electronics.

**Key Parts:** 3D printer, PLA filament, NVIDIA Jetson, 2x RealSense D435i, voltage converter.

> **[Hardware Assembly Guide](hardware/README.md)** - Detailed instructions on how to build your BotBrain
>
> **[Complete Assembly Video](https://youtu.be/K1lyTW0uXOc)** - Full step-by-step video walkthrough of the BotBrain assembly process

### 2. Software Setup

> **[Installation Guide](docs/installation-guide.md)** - New to BotBrain? This guide walks through every installer screen, explains what each field is asking for and where to find the answer, and lists the most common errors and how to fix them. Both install paths below open the same wizard.

**Operating System:**
- **NVIDIA JetPack 6.2** (recommended)
- Other Linux distributions may work but are not officially supported

#### Quick Install (recommended)

Run this single command on the robot's computer:

```bash
curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
```

It first installs the base dependencies and Docker (with its NVIDIA runtime), then clones the BotBrain
repository (into `~/BotBrain`) and launches the interactive configuration
wizard, where you pick your robot model, Wi-Fi network, backend and cameras (the
network interfaces are detected automatically). Once you confirm, it pulls the container images, installs the systemd
services, sets up a local [Supabase](https://supabase.com/docs/guides/self-hosting)
backend for the web dashboard (all keys and passwords generated automatically) and
builds the ROS workspace and the frontend.

Options: `--dir <path>` to install elsewhere, `--branch <name>` for another
branch, `--no-run` to download without launching the wizard.

When the wizard finishes, reboot the system:

```bash
sudo reboot
```

#### Manual Install (alternative)

If you prefer to inspect each step:

1. Install Docker Engine + the compose plugin — see the
   [official Docker installation guide](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository)
   and the [post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/)
   to run Docker without sudo. Then register the NVIDIA runtime in it, which the
   containers use:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

2. Clone the repository and run the installer:

```bash
git clone https://github.com/botbotrobotics/BotBrain.git
cd BotBrain
sudo ./utils/install.sh
```

   This opens the same configuration wizard as the quick install — see the
   [Installation Guide](docs/installation-guide.md) for a walkthrough of
   every screen.

3. Reboot the system:

```bash
sudo reboot
```

> ⚠️ **Warning**
>
> **One installation per machine.** Both paths write the same systemd
> units and the container names are fixed, so a second checkout on the same
> board takes over the first one instead of running beside it. Installing
> again into a different directory repoints `botbrain.service`,
> `web_server.service`, `supabase.service`, `clock_guard.service` and
> `clock_save.service` to the new location, and the
> database (a bind mount inside the checkout) is replaced by an empty one. To
> move an installation, uninstall first — see
> [Uninstalling and resetting](#uninstalling-and-resetting).

#### About the Supabase backend

The web dashboard uses Supabase as its database and file storage. The
installer sets up a **local, self-hosted** instance automatically — no cloud
account needed. It runs as `supabase.service`, alongside the other BotBrain
services:

```bash
sudo systemctl start|stop supabase.service   # manage the backend
sh supabase/run.sh secrets                   # show the generated keys/passwords
```

> **[supabase/README.md](supabase/README.md)** - Details, maintenance and reset instructions

> 🛑 **Caution**
>
> **No login.** The dashboard runs as a single local user with no password, and
> so the anon key grants full access to the database. Keep the robot on a trusted
> network and never expose the Supabase ports to the internet — see the
> [security model](supabase/README.md#security-model-one-local-user-no-rls).

### 3. After the Reboot

Whichever path you took, the system now automatically starts, on every boot,
the Docker containers for all ROS2 nodes, the web server and Supabase.

#### Access the Web Interface

| Access Method | URL |
|---------------|-----|
| Same computer | `http://localhost` |
| Network access | `http://<JETSON_IP>` |

Find your Jetson's IP address:
```bash
hostname -I
```

> ℹ️ **Note**
>
> Ensure both devices are on the same network and port 80 is not blocked by a firewall.


#### Robot linking

There is no account to create: the dashboard runs as a single local user. On the
first boot after installation, the robot shows up by itself on the dashboard's
**Fleet** page, named after its model, ready to connect from any device on the network.
On that same boot, it issues by itself the key that bot_yolo
uses to upload its detections and writes it into a managed block in `.env` (which
is gitignored and never committed — your own values in that file are
preserved). It is self-healing: reset the database and the next boot issues a
fresh key.

To link immediately, without waiting for a reboot:

```bash
sudo ./utils/link_robot.sh
```

Until it is linked, YOLO works normally and simply does not upload anything. Verify
with:

```bash
docker logs yolo 2>&1 | grep "Supabase configured"
```

---

## Frontend Development

The dashboard lives in `frontend/` (Next.js 15). The development server needs a BotBrain Supabase backend responding **on the same machine**: in the browser, the host of the Supabase URL is always replaced by the one in the address bar, and only the port comes from the configuration.

### On the robot

The `web_server_dev` service runs `npm run dev` with the same root `.env` as the production dashboard, on the same port:

```bash
sudo systemctl stop web_server.service   # frees the dashboard port
docker compose up web_server_dev
```

It writes to the same `frontend/.next` as the production build. To go back to the normal dashboard, rebuild before bringing the service up again:

```bash
docker compose up web_server_builder
sudo systemctl start web_server.service
```

### On your machine

Bring up the backend locally ([supabase/README.md](supabase/README.md#setup)) and then:

```bash
cd frontend
cp .env.example .env.local   # URL and anon key: `sh supabase/run.sh secrets`, from the repository root
npm install
npm run dev
```

The variables are documented in `frontend/.env.example` itself. `.env.local` applies only to this case: the containerized dashboard ignores it and reads the root `.env`, generated by `utils/install.sh`.

Before opening a PR, run `npm run lint` and `npm run build`.

---

## Configuration

### Robot Configuration

The installer creates `botbrain_ws/robot_config.yaml` from the template [`utils/templates/robot_config.yaml`](utils/templates/robot_config.yaml) and fills it in; edit it to change something later:

```yaml
robot_configuration:
  robot_model: ""                  # go2, go2w, g1, tita or the name of your custom package
  serial_number: ""                # Identifier for this BotBrain (optional)
  network_interface: ""            # Interface connected to the robot: gets a static IP and is used by DDS
  tita_namespace: ""               # Tita only
  wifi_interface: ""               # Wi-Fi interface controlled by the dashboard's Wi-Fi panel
  wifi_ssid: ""
  wifi_password: ""
  default_map: "dummy.db"          # Map loaded at boot, in {robot_model}_pkg/maps/
  camera_serial_number:
    front: ''                      # Front camera serial (empty = camera off)
    back: ''                       # Back camera serial
```

After editing, restart the stack: `sudo systemctl restart botbrain.service`. If
you change the `network_interface`, also adjust `botbrain_ws/cyclonedds_config.xml`,
which the installer generates from it.

### Camera Configuration

**go2 / go2w** — the camera serial numbers live in the workspace `robot_config.yaml`, under `camera_serial_number` (`front`/`back`); a camera is only launched if its serial is present. The mounting transforms (TFs) are fixed joints in the robot description (`{robot_model}_pkg` xacro/urdf).

**tita** — same as above: the serials go in `robot_config.yaml`. The Tita's
costmaps are built from `front_camera/scan` and `back_camera/scan`, so its
cameras are the primary obstacle sensor, not an accessory.

**g1** — cameras are **optional and not enabled by default**. The G1 maps and navigates
with the MID360 lidar, so no camera takes part in mapping or navigation; they are
only for viewing in the dashboard. We recommend the robot's head camera: unplug it
from the G1's Jetson, plug it into the USB-C port of the BotBrain Jetson and put its
serial under `front`. The BotBrain runs at most two cameras (`front` and `back`), so
the head camera takes one of those slots.

The commented-out `d435_joint` in `botbrain_ws/src/g1_pkg/xacro/robot.xacro` is the
head camera's transform, measured on the torso.

Find your cameras' serial numbers:
```bash
rs-enumerate-devices | grep "Serial Number"
```

---

## Development

### Managing the services

BotBrain runs as three systemd units, and they are the supported way to bring
the stack up and down:

```bash
sudo systemctl restart botbrain.service     # all ROS node containers
sudo systemctl restart supabase.service     # database, auth, storage
sudo systemctl status botbrain.service      # is it up?
journalctl -u botbrain.service -b           # boot logs
```

### Rebuilding after a code change

The colcon install space is a **copy**, not a symlink. Nothing you edit
under `botbrain_ws/src/` reaches the running nodes until you rebuild and restart the
container that hosts them:

```bash
# One package (use yolo_base instead of base for bot_yolo)
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"

# Everything, the way the installer does it
docker compose up builder_base builder_yolo

# Then restart the robot stack so the nodes pick up the new build
sudo systemctl restart botbrain.service
```

Changing `bot_custom_interfaces` has a ripple effect: every package that depends
on it has to be rebuilt, so run the full `builder_base` in that case.
If you **removed** a message or a service, delete that package's build first.
The incremental build keeps the generated code of the removed type and breaks the
Python type support of every Python node:

```bash
docker compose run --rm --no-deps base bash -lc "rm -rf /botbrain_ws/build/bot_custom_interfaces /botbrain_ws/install/bot_custom_interfaces"
```

The frontend follows the same rule — the production container serves a build, so
rebuild it and recreate the server after changing `frontend/`:

```bash
docker compose up web_server_builder
docker compose up -d --force-recreate web_server_prod
```

### Development containers

`docker-compose.yaml` ships two throwaway shells that mount the workspace and
join the same DDS network, handy for running nodes by hand:

```bash
# ROS base image
docker compose up dev -d
docker compose exec dev bash

# The YOLO image (TensorRT, ultralytics)
docker compose up dev_yolo -d
docker compose exec dev_yolo bash
```

These containers only open a shell and can run alongside the stack. If you are going to
launch by hand a node that the stack already runs (the same node name, or the same camera),
stop the stack first (`sudo systemctl stop botbrain.service`) so the two don't
compete for the node.

---

## Uninstalling and resetting

To remove BotBrain, or to move an installation to another directory:

```bash
# 1. Stop and disable the services
sudo systemctl disable --now botbrain.service web_server.service supabase.service \
    clock_guard.service clock_save.timer
sudo rm /etc/systemd/system/{botbrain,web_server,supabase,clock_guard,clock_save}.service \
    /etc/systemd/system/clock_save.timer
sudo systemctl daemon-reload
sudo systemctl start systemd-timesyncd        # the clock guard stops it on every boot
sudo rm -rf /var/lib/botbrain                 # the last time saved by the clock guard

# 2. Remove the containers (from the installation directory)
docker compose down --remove-orphans
(cd supabase && docker compose down)

# 3. Optional: delete the database and the ~55 GB of images
sudo rm -rf supabase/volumes/db/data          # deletes all data
docker image rm botbotrobotics/botbrain:base botbotrobotics/botbrain:yolo
```

To reset only the backend while keeping the installation, see
[supabase/README.md](supabase/README.md#resetting). After wiping the database, the
next boot issues a new robot key automatically.

---

## Add Support for Other Robots / Custom Robots

To add support for a new robot platform to BotBrain:

1. **Backend/ROS2 Stack**: Follow the complete [Creating a Custom Robot Package](botbrain_ws/README.md#creating-a-custom-robot-package) guide
2. **Frontend**: robot profiles are code. Create `frontend/src/config/robot-profiles/profiles/<id>.ts`, register it in `index.ts` and in `model-slug-map.ts` (in the same folder), put the URDF and the meshes in `frontend/public/robot-models/<name>/` and include the model in `frontend/src/components/robot-3d-viewer.tsx`

---

## Troubleshooting

### WebSocket Connection Failed
rosbridge runs in its own container, not inside `bringup`.
- Verify the container is up: `docker compose ps rosbridge`
- Check its logs: `docker compose logs -f rosbridge`
- Verify the node is running: `docker compose exec rosbridge bash -lc "ros2 node list | grep rosbridge"`
- Check that the firewall allows port 9090: `sudo ufw allow 9090`
- Make sure the IP is correct in the robot connection settings in the UI

### Camera Not Detected
- List connected cameras: `rs-enumerate-devices`
- Check USB connections and make sure the cameras have power
- Check the camera serials in `camera_serial_number`, in `robot_config.yaml` (applies to all models)
- Check USB permissions: `sudo usermod -a -G video $USER`

### Docker Issues
- Make sure Docker runs without sudo (see installation instructions)
- Check that the NVIDIA runtime is registered — every service in
  `docker-compose.yaml` requires `runtime: nvidia`:
  ```bash
  docker info --format '{{json .Runtimes}}' | grep -o nvidia
  ```
  On a Jetson there is no `nvidia-smi`; use `jtop` or `tegrastats` on the host to
  watch the GPU.
- View the container logs: `docker compose logs -f bringup`

### A Node Does Not Come Up After Recreating the Container
Most BotBrain nodes are ROS 2 **LifecycleNodes** and nothing transitions them
on its own — `bot_state_machine` drives them on commands from the
dashboard. A freshly recreated container stays in `unconfigured` until something
activates it, and a stuck node blocks everything that depends on it.

```bash
ros2 lifecycle get /<node_name>            # see the current state
ros2 lifecycle set /<node_name> configure  # transition it by hand
```

The Health page in the dashboard shows and controls the whole chain.

### My Change to a ROS Package Has No Effect
The colcon install space is a **copy**, not a symlink: editing anything
under `botbrain_ws/src/` changes nothing until you rebuild. See
[Rebuilding after a code change](#rebuilding-after-a-code-change).

### Frontend Not Loading
- Check the Supabase URL and anon key. For the containerized dashboard they
  live in the **repository root** `.env`; for `npm run dev`, in
  `frontend/.env.local`
- Check the browser console for errors
- If you are using `npm run dev`, confirm that Node.js is v20 or newer: `node --version`

### Robot Not Moving
- Check that twist_mux is publishing: `docker compose exec bringup bash -lc "ros2 topic echo /cmd_vel_out"`
- Verify the robot hardware interface is active: `docker compose exec bringup bash -lc "ros2 lifecycle get /robot_node"`
- Check whether the emergency stop is engaged in the UI

### Need More Help?
Join our [Discord community](https://discord.gg/CrTbJzxXes) for real-time support and discussions with the BotBrain community.

---

## Contributing

We welcome contributions! Whether you're fixing bugs, adding features, improving documentation, or adding support for new robots, your help is appreciated. If you can make BotBrain better or faster, bring it.

Join our [Discord server](https://discord.gg/CrTbJzxXes) to discuss ideas, get help, or coordinate with other contributors.

### Development Workflow

1. **Fork the Repository**
   ```bash
   # Fork via the GitHub UI and clone your fork
   git clone https://github.com/<your-username>/BotBrain.git
   cd BotBrain
   ```

2. **Create a Feature Branch**
   ```bash
   git checkout -b feature/your-amazing-feature
   ```

3. **Make Your Changes**
   - Add tests for new functionality
   - Update relevant README files
   - Ensure all packages build successfully
   - Follow ROS 2 coding standards

4. **Test Thoroughly**

5. **Commit Your Changes**
   ```bash
   git add .
   git commit -m "Add feature: brief description of changes"
   ```

6. **Push to Your Fork**
   ```bash
   git push origin feature/your-amazing-feature
   ```

7. **Submit a Pull Request**
   - Provide a clear description of your changes
   - Reference any related issues
   - Include screenshots or videos for UI/behavior changes

---

## About BotBot

<p align="center">
  <a href="https://www.botbot.bot/aboutus/"><img src="docs/images/brand/botbot_logo.png" alt="BotBot" width="400"></a>
</p>

BotBot turns robots into systems that work: we build the hardware, software and integrations that help organizations put robots into operation. We are an independent integrator, not tied to any manufacturer, with offices and engineering teams in São Paulo (Brazil) and Lisbon (Portugal). This repository is BotBrain Open Source, the free and open-source version. For professional use, BotBot offers BotBrain Pro and accessories such as the CamCam, the Delivery Payload and the BotNet.

<p align="center">
  <a href="https://www.botbot.bot/"><img src="https://img.shields.io/badge/Website-botbot.bot-821DB7?style=for-the-badge" alt="Website"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/YouTube-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="YouTube"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Discord"></a>
</p>

---

## BotBrain Pro

<p align="center">
  <a href="https://www.youtube.com/watch?v=RvX8-R4WAJE">
    <img src="https://img.youtube.com/vi/RvX8-R4WAJE/maxresdefault.jpg" alt="BotBrain Pro video" width="600">
  </a>
  <br>
  <em>▶ Watch the video on YouTube</em>
</p>

The most powerful BotBrain. Pro does everything the Open Source version does and adds what teams and companies need for professional deployments: up to 275 TOPS of edge AI (Jetson AGX Orin 64 GB), L2 LiDAR, two RealSense D455 cameras and centimeter-accurate RTK GPS, 4G/5G connectivity, Wi-Fi 6 and HaLow, native apps for iOS, Android, Windows and macOS, and custom AI models. It works with payloads such as the CamCam (RGB + thermal), the Delivery Payload and the BotNet, with setup, maintenance and dedicated support from BotBot.

<p align="center">
  <a href="https://www.botbot.bot/products/botbrain-pro/"><img src="https://img.shields.io/badge/Learn%20more-BotBrain%20Pro-2a1745?style=for-the-badge" alt="Learn more"></a>
  <a href="https://www.botbot.bot/testdrive"><img src="https://img.shields.io/badge/Book%20your-test%20drive-8A2BE2?style=for-the-badge" alt="Book your test drive"></a>
</p>

---

## Safety

Robots can hurt people and themselves when operated incorrectly or during development. Please observe these safety practices:

- **Use a physical E-stop** - Never rely solely on software stops
- **Rotate API keys** if they leak
- **Test changes first with the robot suspended or in an isolated area**, before operating it near people
- **Keep clear of the robot** during initial testing

> ⚠️ **Disclaimer**
>
> BotBot is not responsible for any failures, accidents, or damages resulting from the use of this software or hardware. The user assumes full responsibility for the safe operation, testing, and deployment of robots using BotBrain.

---

## Third-Party Libraries

See [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md) for a complete list of the frontend and ROS packages used.

---

## License

This project uses **two licenses**:

- **Software and documentation** — [GNU AGPL-3.0](LICENSE)
- **Hardware** — [CERN-OHL-S-2.0](hardware/LICENSE)

See [LICENSING.md](docs/LICENSING.md) for the breakdown of which license applies to each part.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="docs/images/brand/icon.png" width="110">
</p>
