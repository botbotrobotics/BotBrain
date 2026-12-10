<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">Third-Party Dependencies</h1>

<p align="center"><b>Frontend, ROS 2 and backend libraries, with their licenses</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/Next.js-15-000000?logo=nextdotjs&logoColor=white" alt="Next.js 15">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Supabase-self--hosted-3ECF8E?logo=supabase&logoColor=white" alt="Supabase self-hosted">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

This document lists all third-party libraries and packages used in BotBrain.

## Frontend Dependencies

The web dashboard is built with Next.js 15 and React 19.

### Core Framework

| Package | Version | Description |
|---------|---------|-------------|
| next | ^15.5.15 | React framework for production |
| react | ^19.2.5 | UI component library |
| react-dom | ^19.2.5 | React DOM renderer |
| typescript | ^5 | TypeScript support |

### Supabase (Backend)

| Package | Version | Description |
|---------|---------|-------------|
| @supabase/ssr | ^0.6.1 | Server-side rendering support |
| @supabase/supabase-js | ^2.49.8 | Supabase JavaScript client |

### ROS & Robotics

| Package | Version | Description |
|---------|---------|-------------|
| roslib | ^2.0.1 | ROS JavaScript library |
| ros2d | ^0.10.0 | 2D visualization for ROS |
| ros3d | ^0.17.0 | 3D visualization for ROS |
| three | ^0.174.0 | 3D graphics library |
| urdf-loader | ^0.12.4 | URDF robot model loader |
| cbor-js | ^0.1.0 | CBOR encoding for ROS messages |

### UI & Styling

| Package | Version | Description |
|---------|---------|-------------|
| tailwindcss | ^3.4.1 | Utility-first CSS framework |
| tailwind-merge | ^3.0.2 | Tailwind class merging |
| tailwindcss-animate | ^1.0.7 | Animation utilities |
| clsx | ^2.1.1 | Class name utilities |
| lucide-react | ^0.479.0 | Icon library |
| @radix-ui/react-dropdown-menu | ^2.1.6 | Accessible dropdown menus |
| framer-motion | ^12.6.3 | Animations, drag and resize |

### Data Visualization

| Package | Version | Description |
|---------|---------|-------------|
| apexcharts | ^4.5.0 | Interactive charts |
| react-apexcharts | ^1.7.0 | ApexCharts React wrapper |
| recharts | ^2.15.1 | Composable charting library |
| leaflet | ^1.9.4 | Interactive maps |

### Utilities

| Package | Version | Description |
|---------|---------|-------------|
| date-fns | ^4.1.0 | Date manipulation |
| lodash | ^4.17.21 | Utility functions |
| uuid | ^11.1.0 | UUID generation |
| jszip | ^3.10.1 | ZIP file handling |
| nipplejs | ^0.10.2 | Virtual joystick |
| eventemitter2 | ^6.4.9 | Event emitter |
| easeljs | ^1.0.2 | Canvas library |
| langchain | ^1.3.1 | AI chat agent framework |
| @langchain/core | ^1.1.39 | LangChain core abstractions |
| @langchain/anthropic | ^1.3.26 | Anthropic models for the chat agent |
| @langchain/openai | ^1.4.4 | OpenAI models for the chat agent |
| @langchain/google-genai | ^2.1.27 | Gemini models for the chat agent |
| zod | ^4.3.6 | Schema validation |
| react-markdown | ^10.1.0 | Markdown rendering |
| remark-gfm | ^4.0.1 | GitHub-flavored Markdown |
| jspdf | ^4.2.1 | PDF generation |
| qrcode.react | ^4.2.0 | QR code rendering |

### Development & Build

| Package | Version | Description |
|---------|---------|-------------|
| eslint | ^9.22.0 | Code linting |
| eslint-config-next | ^15.2.6 | Next.js ESLint config |
| eslint-plugin-react | ^7.37.4 | React linting rules |
| eslint-plugin-react-hooks | ^5.2.0 | React hooks linting |
| eslint-plugin-unused-imports | ^4.1.4 | Unused imports detection |
| @babel/eslint-parser | ^7.26.10 | Babel ESLint parser |
| @typescript-eslint/parser | ^8.27.0 | TypeScript ESLint parser |
| postcss | ^8 | CSS processing |
| dotenv | ^16.5.0 | Environment variables |
| string-replace-loader | ^3.1.0 | Webpack string replacement |
| @next/bundle-analyzer | ^15.5.15 | Bundle size analysis |

### TypeScript Types

| Package | Version | Description |
|---------|---------|-------------|
| @types/d3 | ^7.4.3 | D3.js type definitions |
| @types/jszip | ^3.4.0 | JSZip type definitions |
| @types/leaflet | ^1.9.16 | Leaflet type definitions |
| @types/lodash | ^4.17.16 | Lodash type definitions |
| @types/node | ^20 | Node.js type definitions |
| @types/react | ^19 | React type definitions |
| @types/react-dom | ^19 | React DOM type definitions |
| @types/react-gauge-chart | ^0.4.3 | Gauge chart types |
| @types/roslib | ^1.3.5 | ROSLIB type definitions |
| @types/three | ^0.174.0 | Three.js type definitions |
| @types/uuid | ^10.0.0 | UUID type definitions |

### Analytics

| Package | Version | Description |
|---------|---------|-------------|
| @vercel/speed-insights | ^1.2.0 | Performance monitoring |

---

## ROS 2 Dependencies

The BotBrain workspace uses ROS 2 Humble and the following packages.

### Core ROS 2

| Package | Description |
|---------|-------------|
| rclcpp | ROS 2 C++ client library |
| rclpy | ROS 2 Python client library |
| rclcpp_lifecycle | Lifecycle node support |
| std_msgs | Standard message types |
| geometry_msgs | Geometry message types |
| sensor_msgs | Sensor message types |
| nav_msgs | Navigation message types |
| std_srvs | Standard service types (`SetBool`, `Trigger`) |
| lifecycle_msgs | Lifecycle state and transition types |
| rcl_interfaces | Parameter services (`SetParameters`, `GetParameters`) |
| diagnostic_msgs | Diagnostic status arrays |
| ament_index_python | Package resource lookup from Python |
| tf2_ros | Transform library |
| robot_state_publisher | Publishes the robot model TF tree |
| xacro | Robot description macros |
| action_msgs | Action status types |
| ament_index_cpp | Package resource lookup from C++ |
| rosidl_default_generators | Interface code generation (`bot_custom_interfaces`) |
| nlohmann_json | JSON library for C++ |
| PyYAML | YAML parsing in launch files and nodes |
| requests | HTTP client for the detection uploads |

### Navigation & Localization

| Package | Description |
|---------|-------------|
| nav2_bringup | Nav2 navigation stack |
| nav2_bt_navigator | Behavior tree navigator |
| nav2_controller | Path following controller |
| nav2_planner | Path planning |
| nav2_behaviors | Recovery behaviors |
| nav2_smoother | Path smoothing |
| nav2_velocity_smoother | Velocity smoothing |
| nav2_waypoint_follower | Waypoint following |
| nav2_lifecycle_manager | Nav2 lifecycle management |
| nav2_common | Nav2 launch utilities |
| nav2_map_server | Serves the static `/map` and writes maps to disk. Runtime dependency of `bot_localization`, which launches its `map_server` and `map_saver_server` |
| nav2_msgs | Nav2 message and service types (`LoadMap`, `SaveMap`) |
| rtabmap_ros | Visual SLAM |
| rtabmap_msgs | RTAB-Map message types |

### Perception

| Package | Description |
|---------|-------------|
| realsense2_camera | Intel RealSense driver |
| image_transport | Image transport |
| cv_bridge | OpenCV bridge |
| OpenCV | Image processing (C++ and Python) |
| depthimage_to_laserscan | Depth to laser conversion |
| pointcloud_to_laserscan | Point cloud to laser conversion |
| livox_ros_driver2 | Livox MID360 LiDAR driver (G1) |

### Communication

| Package | Description |
|---------|-------------|
| rosbridge_server | WebSocket bridge |
| twist_mux | Velocity multiplexer |
| unitree_sdk2 | Unitree SDK (go2, go2w, g1) |
| tita_locomotion_interfaces | Tita locomotion messages |

### AI & Vision

| Package | Description |
|---------|-------------|
| ultralytics | YOLO26 inference |
| TensorRT | NVIDIA GPU acceleration |
| numpy | Numerical arrays |

---

## Backend (Supabase)

The self-hosted backend in `supabase/` runs these images:

| Component | Image | Description |
|---------|---------|-------------|
| PostgreSQL | `supabase/postgres:17.6.1.136` | Database |
| Kong | `kong/kong:3.9.1` | API gateway |
| GoTrue | `supabase/gotrue:v2.189.0` | Auth service |
| PostgREST | `postgrest/postgrest:v14.12` | Data API |
| Storage API | `supabase/storage-api:v1.60.4` | File storage |
| postgres-meta | `supabase/postgres-meta:v0.96.6` | Database metadata API (backs Studio) |
| Studio | `supabase/studio:2026.07.07-sha-a6a04f2` | Admin dashboard |
| Edge Runtime | `supabase/edge-runtime:v1.69.12` | Runs the `robot-api` Edge Function, which uses `@supabase/supabase-js` 2 |

---

## Host Dependencies

Installed on the Jetson itself by `utils/install.sh`, outside any container.

| Package | Version | Description |
|---------|---------|-------------|
| jetson-stats (`jtop`) | pinned to `4.3.2` | Board telemetry. Provides `/run/jtop.sock`, which the containerised `bot_jetson_stats` node connects to. The installer also registers `jtop.service` with systemd by hand — pip ships the unit but never installs it |

## License Information

### Frontend Licenses

Most frontend packages use MIT or Apache 2.0 licenses.

### ROS 2 Licenses

| Package | License |
|---------|---------|
| ROS 2 Core | Apache 2.0 |
| Nav2 | Apache 2.0 |
| RTABMap | BSD |
| Ultralytics (YOLO) | AGPL-3.0 |
| Unitree SDK | Unitree License |

---

## Updating Dependencies

### Frontend
```bash
cd frontend
npm update
npm audit fix
```

### ROS 2 Workspace
The ROS 2 dependencies are baked into the `botbotrobotics/botbrain:base` and `:yolo` images from Docker Hub; updating them means publishing a new image.

---

See the [main README](../README.md) for installation instructions.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="images/brand/icon.png" width="110">
</p>
