# Changelog

All notable changes to BotBrain are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Each release lists what was **added**, **changed**, **removed** and **fixed**, and,
when needed, what you must do to **upgrade**.

## [Unreleased]

## [2.0] - 2026-12-10

BotBrain 2.0 is a full rework of the 1.0 release: the dashboard backend now runs
on the robot, the installer became a one-line command, the robot drivers were
rewritten, and the dashboard gained an AI agent, map editing, waypoint routes
and object detection. It is **not a drop-in update**: read the breaking changes
and the upgrade steps before pulling it onto a 1.0 robot.

### ⚠️ Breaking changes

**License**
- The software and documentation moved from **MIT** to **AGPL-3.0-only**. The
  hardware designs under `hardware/` are now under **CERN-OHL-S-2.0**. See
  [`docs/LICENSING.md`](docs/LICENSING.md) for which license applies where. If
  you redistribute a modified BotBrain, or let users interact with your modified
  dashboard over a network, the AGPL requires you to offer them the source.

**Backend and accounts**
- The dashboard no longer uses a cloud Supabase project. A self-hosted Supabase
  stack now runs on the robot (`supabase/`, `supabase.service`), set up by the
  installer with generated keys. Data stored in a 1.0 cloud project is **not
  migrated**.
- There is **no login anymore**. Every visitor is the same fixed local user and
  row-level security is off, so the anon key gives full access to the database.
  Keep the robot on a trusted network and never expose the Supabase ports to the
  internet (see the [security model](supabase/README.md#security-model-one-local-user-no-rls)).

**Configuration files**
- `botbrain_ws/robot_config.yaml` and `botbrain_ws/cyclonedds_config.xml` are no
  longer tracked by git. The installer generates them from
  `utils/templates/`. A `git pull` on a 1.0 checkout will stop on your edited
  copies (see *Upgrading from 1.0*).
- `robot_config.yaml` fields removed: `robot_name`, `description_file_type`,
  `openai_api_key`. Fields added: `serial_number`, `camera_serial_number.front`,
  `camera_serial_number.back`.
- The per-robot `config/camera_config.yaml` files are gone: camera serials now
  live in `robot_config.yaml`, and a camera is only launched when its serial is
  set.

**Installation layout**
- `install.sh` moved to `utils/install.sh`; `botbrain.service` and
  `web_server.service` moved to `utils/systemd/`, where the installer fills in
  the `BOTBRAIN_WORKSPACE_PATH` placeholder.
- Four new systemd units are installed: `supabase.service`,
  `clock_guard.service`, `clock_save.service` and `clock_save.timer`. The
  uninstall steps in the README were updated accordingly.
- Docker must have the **NVIDIA runtime** registered (`nvidia-ctk runtime
  configure --runtime=docker`); every service in `docker-compose.yaml` uses it.
- The listed compute target is now the **Jetson Orin Nano** (Orin AGX also
  works). The original Jetson Nano is no longer listed. **JetPack 6.2 (L4T R36)**
  is required for YOLO and jtop; the installer warns on other releases.

**ROS 2 workspace**
- **The per-robot namespace is gone.** In 1.0, bringup, twist_mux, rosbridge,
  jetson_stats, localization and the cameras ran under the `robot_name`
  namespace; they now run in the global namespace, so for example
  `/<robot_name>/cmd_vel_out` is now `/cmd_vel_out`. Update any external tool,
  script or bag filter that uses the namespaced names.
- Packages removed: `bot_description`, `joystick-bot`, `bot_rosa`,
  `bot_localization_interfaces`, `bot_jetson_stats_interfaces`.
- All custom interfaces now live in `bot_custom_interfaces`
  (`srv/localization_srv/`, `srv/jetson_stats_srv/`, `srv/yolo_srv/`). Update
  any code that imported the two removed interface packages.
- Interfaces removed: `ControllerButtonsState`, `DeviceInfo`, `Names` (msg);
  `ArmCmd`, `BodyHeight`, `FootRaiseHeight`, `HikvisionParameters`, `LLMPrompt`,
  `MotorControl`, `MoveForward`, `StartMapping`, `StopMapping`, `SwitchGait`,
  `SwitchJoystick`, `Turn` (srv).
- Go2 services removed: `body_height`, `foot_raise_height`, `euler`,
  `continuous_gait`, `switch_gait` and `switch_joystick`. The Go2 keeps `mode`,
  `current_mode`, `speed_level`, `pose`, `light_control`, `obstacle_avoidance`
  and `emergency_stop`. (`Euler.srv` and `ContinuousGait.srv` remain in
  `bot_custom_interfaces`, but no node serves them.) The Go2-W services are
  unchanged.
- `check_4g` was removed from the Wi-Fi services. Scan, connect, radio on/off,
  saved networks and forget network remain.
- Each robot package now runs a single `robot_node` instead of
  `robot_read_node` + `robot_write_node` (+ `controller_commands_node`). The
  Go2, Go2-W and G1 nodes are C++; Tita stays in Python. The state-machine graph
  (`bot_state_machine/config/*.json`) changed to match.
- `twist_mux` inputs `cmd_vel_zero` and `cmd_vel_rosa` were removed, along with
  `zero_vel_publisher`. Priority is now gamepad > virtual joystick > navigation.
- rosbridge no longer starts inside `bringup.launch.py`; it has its own launch
  file and its own container (`rosbridge` service in `docker-compose.yaml`).
- The URDF/XACRO models live inside each `<robot>_pkg`, and each robot's
  `robot_interface.launch.py` starts its own `robot_state_publisher`; there is no
  shared description package.

**Frontend**
- One edition only. `BOTBRAIN_EDITION`, `npm run dev:oss` and
  `npm run build:oss` are gone; use `npm run dev` / `npm run build`.
  `next.config.ts` became `next.config.js`.
- Local development reads `frontend/.env.local` (copy `frontend/.env.example`);
  the containerised dashboard reads the repository-root `.env`, written by the
  installer. Routes `/charts`, `/health`, `/labs`, `/log`, `/missions` and
  `/profile` were removed or renamed (see *Removed* and *Changed*).

### Upgrading from 1.0

Recommended path for a robot installed with 1.0 in `~/BotBrain`. Your 1.0
cloud Supabase data is not carried over.

```bash
cd ~/BotBrain

# 1. Stop the 1.0 stack and remove its containers (the `rosa` container would
#    otherwise be left as an orphan)
sudo systemctl disable --now botbrain.service web_server.service
docker compose down --remove-orphans

# 2. Keep a copy of your settings, then discard the tracked 1.0 config files so
#    the pull can replace them (the installer recreates both from templates)
cp botbrain_ws/robot_config.yaml ~/robot_config_v1.yaml
git checkout -- botbrain_ws/robot_config.yaml botbrain_ws/cyclonedds_config.xml
git pull

# 3. Drop the 1.0 build: it still contains generated code for packages and
#    interfaces that no longer exist, which breaks the incremental build
sudo rm -rf botbrain_ws/build botbrain_ws/install botbrain_ws/log

# 4. Re-run the installer (new wizard, new services, local Supabase) and reboot
sudo ./utils/install.sh
sudo reboot
```

Alternatively, run the one-line installer on a clean JetPack 6.2 image:

```bash
curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
```

After upgrading, also:
- Copy any custom values from `~/robot_config_v1.yaml` into the new
  `robot_config.yaml` (the fields changed, see *Configuration files*).
- Update external tools that used namespaced topics (see *ROS 2 workspace*).
- Enter your AI provider key in **Settings** on each browser you use. The 1.0
  `openai_api_key` in `robot_config.yaml` is no longer read.
- Expect the first YOLO start to take a few minutes while the TensorRT engine
  for `yolo26s` is built (JetPack 6.2 required).

### Added

**Installation and operations**
- One-line installer `utils/get-botbrain.sh`: installs git, curl, openssl,
  dialog, Docker with the compose plugin and the NVIDIA runtime, clones the
  repository and launches the wizard. Options `--dir`, `--branch`, `--no-run`.
- The wizard now detects network interfaces automatically, offers a **local or
  custom Supabase backend**, sets the Jetson to its highest power mode
  (MAXN_SUPER / MAXN), installs a pinned `jetson-stats` and makes sure
  `jtop.service` is up, and checks the L4T release.
- **Clock guard** (`utils/clock_guard.sh`, `clock_guard.service`,
  `clock_save.timer`): restores the last saved time before Docker starts and
  saves it every minute, so a Jetson without an RTC battery does not boot into
  1970 and break JWT validation and the API gateway.
- **Robot linking** (`utils/link_robot.sh`, run by `supabase.service` on every
  boot): registers the robot on the Fleet page and issues the API key that
  `bot_yolo` uses to upload detections, written to a managed block in `.env`.
  Self-healing after a database reset.
- README sections *Development* (managing the services, rebuilding after a code
  change, development containers) and *Uninstalling and resetting*.

**Backend (`supabase/`)**
- Minimal self-hosted Supabase stack: Postgres 17, PostgREST, GoTrue, Realtime,
  Storage, Kong, Studio, Meta and the Edge runtime, with `setup.sh`
  (generates every secret) and `run.sh` (`start`, `stop`, `migrate`, `secrets`,
  `logs`, …).
- SQL migrations `001`–`008`, applied automatically by the installer: schema,
  avatar storage, YOLO detections, robot API keys, single-user mode, paths,
  navigation preferences and realtime publication. New tables compared to 1.0:
  `places`, `paths`, `spatial_memories`, `maps_data`, `yolo_data` and
  `robot_api_keys`.
- `robot-api` Edge Function: the robot's only entry point into the database
  (`/upload`, `/data`), restricted to the `yolo_data`, `maps_data` and
  `sound_clips` tables.
- Live updates over Supabase Realtime: new detections, waypoints, paths and
  places appear on open pages without a reload.

**Dashboard**
- **AI chat agent** (`/ai`, agent chat in the command bar) running on your own
  Anthropic, OpenAI or Gemini key. The key is entered on the Settings page and
  stored in that browser only, so each device needs its own. Its tools
  cover navigation (`go_to_place`, `go_to_coordinates`, `run_waypoint_route`,
  `plan_mission`, `patrol_coverage`, `explore`), perception (`see`, `look`,
  `locate_object`, `search_for_object`, `inspect_object`, `read_instrument`,
  `follow_visual`, `face_object`), memory (`save_memory`, `recall_memory`,
  `label_place`, spatial memories), robot control (`set_posture`,
  `perform_gesture`, `set_light`, `set_emergency_stop`, `move_relative`) and
  watches (`arm_watch` / `disarm_watch`). Server-side proxies for the three
  providers, embeddings and web search under `/api/agent/`.
- **Object detection page** (`/ai`): live YOLO detections, their history with
  the image of each one, and a filter/settings panel (`SetYoloFilter`).
- **Waypoints page** (`/waypoints`), replacing the 1.0 Missions page: places,
  waypoint routes and drawn paths (followed through Nav2 `FollowPath`), with a
  fullscreen map, the planned path and the local costmap. New `PlacesWidget`
  and `WaypointsWidget` for My UI (the latter replaces `MissionsWidget`).
- **Map editor** (`/map-edit`): clean up the loaded occupancy grid in the
  browser and write it back to the robot, with a one-level backup, plus an
  AI-assisted cleanup pass.
- **Map quality**: the Maps page reports the quality of a map (`/analyze_map`)
  and a warning shows before navigating when localization confidence is poor
  (`useLocalizationConfidence`).
- **Resume mapping** on an existing map, in addition to new maps.
- **3D lidar in the cockpit**: the 3D view shows the robot's point cloud
  (`/pointcloud`, bridged from the Go2's L1 LiDAR or the G1's MID360).
- **Mobile cockpit** layout and camera view modes.
- **G1 gestures** (face wave, high wave, kiss, clap) from the command bar.
- **Go2-W robot profile** and its 3D model for the dashboard's 3D view.
- **System restart** of BotBrain from the health page (`/botbrain`).
- **PWA manifest** and icons: the dashboard can be installed to a phone or
  tablet home screen.
- **Languages**: Spanish, French and Chinese, in addition to English and
  Portuguese.
- Off-thread decoding of point clouds, laser scans, occupancy grids and images
  (`src/workers/`), a bundle analyzer (`npm run analyze`) and automatic reload on
  stale chunks after a redeploy.

**ROS 2**
- **Object detection is now a released feature** (it was marked *coming soon*
  in 1.0). `bot_yolo` was rewritten as a lifecycle node: **YOLO26** models, TensorRT engine
  exported on first run (GPU or DLA), `yolo/set_filter` service, and upload of
  detections and images to the robot's Supabase with per-track de-duplication
  and cooldown.
- `bot_localization`: `AnalyzeMap` service (read-only analysis of RTAB-Map
  databases), `map_relay` and `map_server_control` so that rtabmap is the only
  `/map` publisher while mapping and Nav2's `map_server` serves it during
  localization, and a C++ `compressed_realsense` node.
- `bot_bringup`: `rosbridge.launch.py` and `supabase_uploader.py` (shared
  client for the `robot-api` function).
- `bot_jetson_stats`: `diagnostic_stats_terminal_viewer.py`.
- `go2_pkg`: republishes the robot's own L1 LiDAR cloud on `pointcloud` and
  converts it to a laser scan (`pointcloud_to_laserscan`), as the Go2-W and G1
  already did.
- `go2_pkg` / `go2w_pkg`: a 100 ms `cmd_vel` watchdog in `robot_node` brakes the
  robot if `cmd_vel_out` stops arriving while it is moving.

**Hardware**
- Assembly documented with photos: 14 BotBrain assembly steps, Go2, G1 and Tita
  mounting steps, wiring diagram and connection cables.
- New parts: rear screw and rear-screw threaded insert for the BotBrain case;
  interface screws and threaded inserts for the Go2, G1 and Tita interfaces
  (3MF, STL and STEP for every part).
- `hardware/LICENSE` (CERN-OHL-S-2.0) and `hardware/Tita/third_party/` holding
  the Tita expansion-board schematic with its own notice and LGPL-3.0 license.

**Documentation**
- `docs/LICENSING.md`, `frontend/README.md`, `supabase/README.md`.
- Rewritten `docs/installation-guide.md` with every installer screen and the
  common errors.
- Chinese translations renamed from `README_zh-CN.md` to `README_zh.md`.

### Changed

- **README** restructured: feature grid, quick vs manual install, after-reboot
  steps, development and uninstall sections, Discord links.
- **Robot drivers**: Go2, Go2-W and G1 drivers rewritten in C++ on the official
  Unitree DDS, with telemetry, commands and controller handling in one lifecycle
  `robot_node`. The G1 `mode` service now also drives the gestures.
- **Mapping flow**: RTAB-Map publishes `/map` only while mapping; in
  localization a Nav2 `map_server` serves the saved grid and can be switched on
  demand. The Stop-Mapping save in the dashboard has an upper time bound instead
  of waiting forever.
- **Default map**: `default_map` now defaults to `dummy.db` (was empty), and if
  the configured map file is missing, localization falls back to `dummy.db` with
  a warning. The cameras used for mapping are chosen from the serials in
  `robot_config.yaml`.
- **YOLO defaults**: model `yolo26s` (was `yolo11n`), confidence 0.50 (was
  0.25), tracking off by default with ByteTrack (was on with BoT-SORT), input
  size `[480, 640]`. Parameters moved to `config/yolo_params.yaml`; the
  Ultralytics runtime state under `models/Ultralytics/` is gitignored.
- **Navigation cancel** (`nav2_utils`) now cancels both `NavigateToPose` and
  `FollowWaypoints` goals and waits for them to report a terminal status.
- **CycloneDDS template**: multicast allowed, 64 kB max message size, 10 MB
  socket receive buffer and a 500 kB high watermark.
- **`robot_select.sh`** waits (up to 60 s) for the robot's network interface to
  have an IPv4 address before sourcing the robot setup, so CycloneDDS does not
  abort at boot while the interface is being reconfigured.
- **Docker Compose**: `builder_yolo` waits for `builder_base`; the YOLO
  container receives `SUPABASE_KEY` / `SUPABASE_URL`; the web server reads the
  root `.env`.
- **Dashboard routes**: `/health` is now `/botbrain`, `/missions` is now
  `/waypoints`; profile settings moved into `/settings` (theme colour, speed
  profile, gamepad mapping, agent keys); the home page redirects to
  `/dashboard`.
- **Robot profiles**: the Go2 is shown as "Go2" (was "Go2-R1").
- **Frontend dependencies**: React 19.0 → 19.2 and Next.js 15.5 (declared range
  raised from `^15.2.6` to `^15.5.15`). Added LangChain (`@langchain/anthropic`,
  `@langchain/openai`, `@langchain/google-genai`, `@langchain/core`), Zod,
  react-markdown and remark-gfm for the agent chat. ROS 2 Humble, Nav2,
  RTAB-Map and CycloneDDS are unchanged.
- **Hardware**: `top_case` replaced by the redesigned `top_lid`; the Go2 and
  Go2-W share one interface; recommended material PLA+ with a 0.2 mm nozzle,
  validated on a Bambu Lab H2D; the BOM now lists the Jetson Orin Nano
  Developer Kit with its antenna frame, 20 cm and 30 cm USB cables, the DC-DC
  converter requirements, an RJ45 cable and an XT-30 pigtail.
- Per-package Portuguese READMEs (`README_pt.md`) were dropped; translations are
  kept for the top-level, hardware and software guides under `docs/i18n/`.
- `docs/DEPENDENCIES.md` expanded to the new frontend and ROS dependencies.

### Removed

- **ROSA** natural-language control (`bot_rosa`, `rosa` service,
  `cmd_vel_rosa`), replaced by the dashboard's AI agent.
- **Physical joystick on the robot** (`joystick-bot`, `joystick_interface`,
  `controller_commands_node`). Gamepads connected to the browser, the virtual
  joysticks and keyboard control work as in 1.0.
- `bot_description` (models moved into the robot packages) and
  `zero_vel_publisher`.
- `network_mode_publisher` / "Network Manager" accessory node in
  `bot_jetson_stats`.
- Go2 / Go2-W `*_video_stream.py` nodes (the robot's own camera as a ROS image).
- G1 arm-pose control (`arm_poses.txt`, `ArmCmd`), replaced by the gesture
  presets.
- Dashboard: Supabase Auth login/sign-up, user profiles with avatars, the
  `/charts`, `/labs`, `/log` and `/profile` pages, the thermal camera view (and
  its topic in the Go2 profile), and the Audio, Microphone, Sound Clips, TTS
  Presets and Delivery widgets.
- Installer screens: Robot Name, Description File Type, OpenAI API Key, manual
  network and Wi-Fi interface selection, camera model selection.
- `docs/SUPABASE_SETUP.md`, `docs/g1-wifi-setup.md`, `utils/g1_wifi.bash` and
  `frontend/storage-policies.sql` (superseded by the self-hosted stack and the
  installer).
- `@vercel/speed-insights` and the Vercel build script from the frontend.

### Fixed

- Boots after a long power-off no longer start the stack with a 1970 clock
  (clock guard).
- A rosbridge crash no longer takes down the whole `bringup` container, and a
  crash of `rosbridge_websocket` or `rosapi` now restarts its own container.
- `robot_node` no longer aborts at boot when CycloneDDS binds the interface
  before it has an address.
- Cancelling navigation during a waypoint pause no longer leaves the goal
  running.

## [1.0] - 2026-05-18

First public release: 3D-printable enclosure for the Jetson and two RealSense
D435i, ROS 2 Humble workspace (bringup, state machine, RTAB-Map localization,
Nav2, YOLO, drivers for Unitree Go2 / Go2-W / G1 and DirectDrive Tita) and the
Next.js dashboard backed by a cloud Supabase project.

[Unreleased]: https://github.com/botbotrobotics/BotBrain/compare/v2.0...HEAD
[2.0]: https://github.com/botbotrobotics/BotBrain/compare/v1.0...v2.0
[1.0]: https://github.com/botbotrobotics/BotBrain/releases/tag/v1.0
