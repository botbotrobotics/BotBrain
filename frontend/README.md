<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../docs/images/features/controls.png" alt="" width="48" align="absmiddle"> BotBrain Frontend</h1>

<p align="center"><b>Web Dashboard for Robot Control and Monitoring</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/Next.js-15-000000?logo=nextdotjs&logoColor=white" alt="Next.js 15">
  <img src="https://img.shields.io/badge/React-19-61DAFB?logo=react&logoColor=black" alt="React 19">
  <img src="https://img.shields.io/badge/TypeScript-3178C6?logo=typescript&logoColor=white" alt="TypeScript">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

The web dashboard of BotBrain (open-source edition): a Next.js 15 + React 19
app that talks to the robot over rosbridge and stores its data in the
self-hosted Supabase that ships with this repository. On a robot install it is
built and served by the `web_server_builder` / `web_server_prod` services of
the root `docker-compose.yaml`.

## What's included

| Route | What it does |
|---|---|
| `/dashboard` | Robot status overview and quick access to the other pages |
| `/cockpit` | Teleoperation (joystick, keyboard, gamepad), camera feeds, 2D map and 3D view with the robot's lidar; desktop and mobile layouts |
| `/my-ui` | Custom dashboards built from drag-and-drop widgets |
| `/fleet` | Add robots by LAN address and connect to them |
| `/maps` | Record, load, resume and delete maps; set the default map; map quality |
| `/map-edit` | Edit the occupancy grid of the loaded map |
| `/waypoints` | Places, waypoint routes and drawn paths (followed through Nav2 FollowPath), with a fullscreen map, the planned path and the local costmap |
| `/botbrain` | Jetson health: CPU, GPU, memory, power, Wi-Fi, system controls |
| `/ai` | YOLO object detections and their history |
| `/settings` | Appearance, controls, gamepad mapping and the agent chat's provider keys |
| `/audit` | Audit log of operator actions |

Across pages: a side command bar with the robot's actions and emergency stop, a
warning before navigating when localization is poor, an agent chat that runs on
your own OpenAI / Anthropic / Gemini key, and five languages (en, pt, es, fr,
zh).

## No login

This edition has no accounts. Every visitor is the same fixed local user,
`LOCAL_USER_ID` in [`src/utils/local-user.ts`](src/utils/local-user.ts), and
the database runs with row-level security off. Code that needs a user id uses
`LOCAL_USER_ID` directly; `supabase.auth.getUser()` / `getSession()` return
nothing here, so never gate anything on them. What this means for security is
described in [Security model](../supabase/README.md#security-model-one-local-user-no-rls).

## Running it

- **On the robot:** the installer builds and starts it — see
  [Installation](../README.md#installation). After changing code, follow
  [Rebuilding after a code change](../README.md#rebuilding-after-a-code-change).
- **Local development (`npm run dev`):** see
  [Frontend Development](../README.md#frontend-development) and
  [`.env.example`](.env.example).
- **Database and storage:** see [`supabase/README.md`](../supabase/README.md).

## Project structure

```
src/
├── app/                 # Routes (table above) and API routes for the agent chat
├── components/
│   ├── cockpit/         # Cockpit panels, mobile cockpit, 3D scene helpers
│   ├── maps/            # Maps page panels (tabs, quality)
│   ├── widgets/         # My UI widgets
│   ├── ui/              # Shared UI pieces (buttons, popups, toolbars)
│   ├── robot-3d-viewer.tsx      # three.js + urdf-loader scene
│   └── robot-command-bar.tsx    # Side command bar
├── config/robot-profiles/   # Per-robot profiles: g1, go2, go2w, tita
├── contexts/            # Robot connection, header, localization, notifications…
├── hooks/ros/           # One hook per ROS topic, service or action
├── services/            # Supabase reads and writes (places, routes, paths, layouts…)
├── utils/ros/           # TopicManager, topic/service names, /tf_static resolver
├── utils/translations/  # en, pt, es, fr, zh
└── workers/             # Off-thread decoding: point clouds, scans, grids, images
```

## ROS interface

The dashboard connects to rosbridge at `ws://<robot>:9090`
(`NEXT_PUBLIC_ROS_PORT` overrides the port). Topic names live in
[`src/utils/ros/topics-and-services.tsx`](src/utils/ros/topics-and-services.tsx)
and in the hooks under [`src/hooks/ros/`](src/hooks/ros/); the main ones:

| Purpose | Name |
|---|---|
| Teleoperation | `/cmd_vel_joy`, `/cmd_vel_nipple` |
| Robot pose | `/map_odom` (falls back to `/odom`) |
| Map, plan, costmap | `/map`, `/plan`, `/local_costmap/costmap` |
| 3D lidar | `/pointcloud` — the robot packages bridge their own sensor onto it |
| Localization quality | `/localization_pose` |
| Navigation | actions `navigate_through_poses`, `/follow_waypoints`, `/follow_path` |
| Maps | `rtab_manager` services: `/list_db_files`, `/load_database`, `/save_database`, `/delete_database`, `/get_current_database`, `/set_default_map`, `/get_default_map`, `/analyze_map`, `/set_mapping`, `/set_localization` |
| Emergency stop | service `emergency_stop` |

## Tech stack

Next.js 15, React 19, TypeScript, Tailwind CSS 3, Radix UI, Framer Motion,
three.js + urdf-loader, roslib, Supabase JS, LangChain (agent chat), nipplejs
(virtual joystick), Recharts and ApexCharts.

## License

AGPL-3.0-only, like the rest of the BotBrain software — see
[`docs/LICENSING.md`](../docs/LICENSING.md).

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../docs/images/brand/icon.png" width="110">
</p>
