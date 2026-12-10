<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../../../docs/images/features/ai.png" alt="" width="48" align="absmiddle"> bot_yolo</h1>

<p align="center"><b>ROS2 YOLO Inference + Tracking (Ultralytics / TensorRT)</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

A ROS 2 package that runs Ultralytics YOLO with a TensorRT engine for fast object detection (and optional tracking) on NVIDIA Jetson. It subscribes to a camera `sensor_msgs/Image`, performs inference, publishes an annotated JPEG, and publishes detections as compact JSON.

## Features

- **Lifecycle node architecture**
- **TensorRT export-on-first-run**: exports an FP16 `.engine` from a `.pt` if missing (GPU or DLA build device)
- **Detection or tracking**: `predict()` or `track()` (BoT-SORT / ByteTrack via Ultralytics tracker cfg)
- **Annotated output**: publishes annotated JPEG `CompressedImage`
- **Detections as JSON**: publishes compact JSON for easy integration
- **Runtime control service**: confidence, class filter, inference enable/disable, tracking on/off, uploader on/off — no restart needed
- **Detection upload**: pushes the annotated frame + a database row to Supabase, with per-track dedupe (optional, off by default)
- **YAML configuration**: user-tunable parameters live in `config/yolo_params.yaml`

## Table of Contents

- [Features](#features)
- [Installation](#installation)
- [Quick Start](#quick-start)
- [Configuration](#configuration)
- [Published Topics](#published-topics)
- [Runtime Control — yolo/set_filter](#runtime-control--yoloset_filter)
- [Uploading Detections](#uploading-detections)
- [Tracking Behavior](#tracking-behavior)
- [Models and the TensorRT Engine](#models-and-the-tensorrt-engine)
- [Lifecycle Management](#lifecycle-management)
- [Directory Structure](#directory-structure)
- [Dependencies](#dependencies)
- [Troubleshooting](#troubleshooting)
- [Credits](#credits)
- [License Notice](#license-notice)

## Installation

### Prerequisites

- ROS 2 (Humble or later)
- Python 3
- OpenCV + cv_bridge
- Ultralytics
- NVIDIA GPU runtime suitable for TensorRT (Jetson recommended; DLA build optional)

### Install Python Dependencies
NOTE: if you are working with ```botbrain_ws```, you can skip this step

```bash
pip3 install ultralytics
```

### Build the Package

`bot_custom_interfaces` provides the `SetYoloFilter` service type this package depends on; `builder_yolo` waits for `builder_base`, which builds it. From the repository root:

```bash
docker compose up builder_yolo
```

## Quick Start

### Launch the Node

```bash
ros2 launch bot_yolo yolo.launch.py
```

The launch injects `pt_path`/`engine_path` (resolved from `config/yolo_params.yaml` + `models/yolo/`); running the executable directly without it leaves `configure` refusing to start.

### Configure and Activate (Lifecycle)

The node starts in the **unconfigured** state. To run inference:
```bash
ros2 lifecycle set /yolo_node configure
ros2 lifecycle set /yolo_node activate
```
Inspect node state
```bash
ros2 lifecycle get /yolo_node
```
Inspect outputs
```bash
# annotated image (compressed)
ros2 topic echo /yolo/image_compressed

# JSON detections
ros2 topic echo /yolo/detections
```

## Configuration

The main configuration file is:
- `config/yolo_params.yaml`

This file contains the parameters most users will change: input/output topics, model files, inference knobs, tracking, and overlay settings.

### Default Configuration
```yaml
yolo_node:
  ros__parameters:
    topics:
      camera: "front_camera/color/image_raw"       # input camera image topic (subscribed)
      image_compressed: "yolo/image_compressed"     # annotated JPEG output topic (published)
      detections: "yolo/detections"                 # detections JSON output topic (published)

    model:
      pt_name: "yolo26s.pt"          # PyTorch weights (source for engine build)
      engine_name: "yolo26s.engine"  # TensorRT engine (used for inference)
      imgsz: [480, 640] # network input size [H, W]
      conf: 0.50 # minimum confidence for a detection to be accepted (0.0-1.0)
      device: "0" # load/inference device: "0" = GPU | "cpu"
      export_device: "0" # engine BUILD device: "0" = GPU (FP16) | "dla:0" = DLA + GPU fallback

    tracking:
      use_tracking: false  # true = model.track() (keeps IDs); false = model.predict()
      tracker_cfg: "bytetrack.yaml" # "botsort.yaml" (robust) or "bytetrack.yaml" (fast)

    draw:
      draw_labels: true
      label_every_n: 1  # draw text every N frames (1 = every frame)
      line_thickness: 2
      font_scale: 0.5
      font_thickness: 1

    upload:                     # see "Uploading Detections" below
      session_id: ""            # groups detections of one run; empty = auto UUID
      object_filter: "0"        # classes to upload ("person,car" or "0,2"); empty = all
      track_cooldown_sec: 2.0   # min seconds between uploads of the same track id
      track_cache_max: 512      # max tracks kept for cooldown/dedupe
      track_dedupe_once: true   # upload each track id only once
      require_tracked: true     # only upload detections that have a track id
      upload_image: true        # also upload the JPEG (not just the DB row)
      upload_jpeg_quality: 85   # JPEG quality (0-100) for the uploaded image

    jpeg_quality: 50 # JPEG quality (0-100) of the annotated image
```

Behavior:
- Model file names (`pt_name`/`engine_name`) live under `src/bot_yolo/models/yolo/`; the launch turns them into absolute paths.
- If the `.engine` does not exist, the node builds it from the `.pt` during **configure** (`export_device`: `"0"` = GPU FP16, `"dla:0"` = DLA + GPU fallback), then writes it back so identical boards can skip the build next time.

## Published Topics

| **Topic** | **Type** | **Description** |
|---|---|---|
| `yolo/image_compressed` | `sensor_msgs/CompressedImage` | Annotated image as JPEG |
| `yolo/detections` | `std_msgs/String` | JSON payload with detections |

### Subscribed Topics

| **Topic** | **Type** | **Description** |
|---|---|---|
| `front_camera/color/image_raw` | `sensor_msgs/Image` | Native RGB8 camera input (BEST_EFFORT, depth 1) |

### Detections JSON Format

Published on `yolo/detections` as a JSON string:
```json
{
  "detections_num": "2",
  "detected_objects": [
    {"object_id": "0", "object": "person", "confidence": "0.956", "track_id": 1},
    {"object_id": "2", "object": "car",    "confidence": "0.892", "track_id": null}
  ]
}
```
`track_id` is only set while tracking is enabled.

## Runtime Control — `yolo/set_filter`

Service type: `bot_custom_interfaces/srv/SetYoloFilter`. Adjustable at runtime, no restart needed:

| **command** | **Effect** | **Uses field** |
|---|---|---|
| 1 | set confidence threshold (model **and** upload filter) | `conf` |
| 2 | set the upload class filter | `classes` |
| 3 | enable/disable inference | `value` |
| 4 | enable/disable tracking | `value` |
| 5 | enable/disable the uploader | `value` |

```bash
ros2 service call /yolo/set_filter bot_custom_interfaces/srv/SetYoloFilter "{command: 4, value: true}"
ros2 service call /yolo/set_filter bot_custom_interfaces/srv/SetYoloFilter "{command: 1, conf: 0.6}"
ros2 service call /yolo/set_filter bot_custom_interfaces/srv/SetYoloFilter "{command: 2, classes: ['person']}"
ros2 service call /yolo/set_filter bot_custom_interfaces/srv/SetYoloFilter "{command: 5, value: true}"
```

The model **always detects every COCO class** — there is no class filter on inference. `command: 2` filters what the *uploader* sends, so `/yolo/detections` keeps publishing everything. Commands 1 and 2 are accepted while the uploader is disabled, so it is already configured when you turn it on.

> ⚠️ **Warning**
>
> **Nothing set through this service survives a restart.** The node has no
> parameter callback: it re-reads `config/yolo_params.yaml` on every lifecycle
> transition, so confidence, the class filter, tracking and the uploader all
> revert to the file's values whenever the node is reconfigured — including a
> plain `docker compose restart yolo`. After a restart the uploader is off again
> and the filter is back to `person` only. To change the defaults, edit
> `config/yolo_params.yaml` and rebuild; the service is for a running session.

## Uploading Detections

Off by default. When enabled (`command: 5`), a second 10 Hz timer in its own callback group consumes the latest (frame, detections) pair and pushes it to Supabase — a row into the `yolo_data` table and the annotated JPEG into the `yolo_images` bucket. Running it on a separate timer means a slow upload never stalls inference.

Two modes, chosen by whether tracking is on:

- **Tracking on** — continuous upload. Each `track_id` is uploaded once (`upload.track_dedupe_once`) and then rate-limited by `upload.track_cooldown_sec`, so a person standing in frame produces one row, not 300. Images land in `yolo_images/<user_id>/<robot_id>/<session_id>/<track_id>/`.
- **Tracking off** — there are no track ids to dedupe against, so the node uploads **one** frame and disables the uploader again (log: `upload snapshot done (tracking off); uploader disabled.`). Images land under `.../<session_id>/untracked/`.

### Configuration

The robot reads one environment variable (wired in `docker-compose.yaml` from the repo-root `.env`):

| Variable | Required | Purpose |
|---|---|---|
| `SUPABASE_KEY` | yes | robot API key, `rb_<32 hex>` |
| `SUPABASE_URL` | no | Kong endpoint; defaults to `http://localhost:8000` |

You do not set these by hand: `utils/link_robot.sh` writes them into the root `.env` on every boot (run `sudo ./utils/link_robot.sh` to link right away). Rotation and auditing are in [supabase/README.md](../../../supabase/README.md#robot-detection-uploads-bot_yolo).

Uploads go to the `robot-api` Edge Function, which resolves the owning account from the key and stamps `user_id` on every row and storage path. That is why the robot needs no `user_id` and no `service_role` key. The same contract is used by the hosted edition, so this client is shared between the two.

Run `sh supabase/run.sh migrate` once so `003_yolo_detections.sql` creates the table and the bucket, and `004_robot_api_keys.sql` the key table.

**If any required variable is missing the node still runs.** `configure` logs `SupabaseUploader not available: …`, inference and both topics work exactly as before, and `command: 5` becomes a no-op. Nothing about detection depends on Supabase.

> 🛑 **Caution**
>
> **Security note:** only the SHA-256 of the key is stored, in `robot_api_keys`, and it can be revoked with one `UPDATE`. The Edge Function restricts writes to the tables in its whitelist and to the owning account's own storage prefix. Note that Kong's `/functions/v1` route carries no `key-auth` plugin, so the key is the only thing guarding the endpoint — keep the Kong port on the robot's own network; do not expose it to the internet.

## Tracking Behavior

- **Tracking on** — `model.track()` with BoT-SORT (or ByteTrack, see `tracker_cfg`). Inference is throttled to ~3 Hz (`INFER_INTERVAL_TRACKING`) because tracking is CPU-heavy; detections carry stable `track_id`s.
- **Tracking off** — plain `predict()` at the full 10 Hz timer rate.
- **Turning tracking off fully detaches the tracker** (`YoloModel._teardown_tracker`). This matters: Ultralytics registers tracker callbacks on the first `track()` call and never removes them, so without the teardown BoT-SORT (including its optical-flow motion compensation) keeps running inside every `predict()` — at 10 Hz that pinned ~3 CPU cores. The teardown removes the callbacks and the tracker state.
- **Re-enabling tracking starts a fresh id sequence** (ids restart from 1).

## Models and the TensorRT Engine

Model files live in `src/bot_yolo/models/yolo/` (kept in the **source** tree so the runtime-generated engine is writable). File names come from the config (`model.pt_name` / `model.engine_name`); the launch turns them into absolute paths.

- On startup the node loads the committed `.engine` if present; otherwise it builds an FP16 engine from the `.pt` (`model.export_device`: `"0"` = GPU, `"dla:0"` = DLA with GPU fallback) and writes it to `models/yolo/`. Committing the engine lets identical boards skip the build.
- Inference always loads the engine with the GPU index (`model.device`), even for DLA-built engines — `dla:0` is only valid at export time.
- The engine is loaded **once** at boot. Careful with `Model.names` in Ultralytics: on an `.engine` model it is a property that silently spins up (and discards) a whole TensorRT load per access until a predictor exists — read it only after the warmup inference.

## Lifecycle Management

### Lifecycle states:
- **Unconfigured**: no inference resources allocated
- **Inactive**: configured, but not running inference
- **Active**: inference running, publishing outputs
- **Finalized**: cleaned up and shut down

### Lifecycle commands:
```bash
ros2 lifecycle set /yolo_node configure
ros2 lifecycle set /yolo_node activate
ros2 lifecycle set /yolo_node deactivate
ros2 lifecycle set /yolo_node cleanup
ros2 lifecycle set /yolo_node shutdown
```

## Directory Structure
```
bot_yolo/
├── scripts/                  # Executables / Python nodes
│   ├── yolo_node.py          # Lifecycle node: timers, topics, set_filter service
│   └── lib/
│       ├── yolo_model.py     # YoloModel: engine build/load, predict/track, drawing
│       └── update.py         # Update: filtering, per-track dedupe, Supabase upload
├── config/
│   └── yolo_params.yaml      # Node parameters (topics, model, tracking, draw, upload)
├── launch/
│   └── yolo.launch.py        # Injects model paths from config + models/yolo/
├── models/
│   └── yolo/                 # .pt weights + generated .engine files (writable)
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Dependencies

ROS 2 Packages
- rclpy
- sensor_msgs
- std_msgs
- cv_bridge
- bot_custom_interfaces
- bot_bringup (only for the uploader; imported lazily, so the node runs without it)

Python / External
- opencv-python (or system OpenCV)
- ultralytics
- requests (only for the uploader)

## Troubleshooting

### `pt_path`/`engine_path` are empty on configure

- The node was started without the launch file; use `ros2 launch bot_yolo yolo.launch.py`.

### Engine export fails / first start is slow

- The TensorRT engine is being built from the `.pt` (can take minutes on Jetson); commit the generated `.engine` to skip it next time.
- Verify `pt_path` exists and the TensorRT / CUDA runtime is installed and compatible.
- Check available GPU memory (engine export may require significant VRAM).

### Input topic mismatch

- Confirm the camera topic name in `config/yolo_params.yaml` (`topics.camera`).
- Ensure the input message type is `sensor_msgs/Image`.

### CPU rising after toggling tracking

- Should not happen (see [Tracking Behavior](#tracking-behavior)); if it does, check that `set_tracking(False)` still runs the tracker teardown.

### `SupabaseUploader not available` on configure

- Expected when the uploader is not configured — detection keeps working, only `command: 5` is inert. To enable it, set the variables listed in [Uploading Detections](#uploading-detections).
- If they *are* set, the message includes the reason: a missing variable names itself, while a connection error points at `SUPABASE_URL` (is the stack up? `sh supabase/run.sh status`).

### Uploader enabled but nothing arrives

- With tracking **off** only a single frame is uploaded, then the uploader disables itself by design. Enable tracking first (`command: 4`) for continuous upload.
- `upload.object_filter` defaults to `"0"` — only the `person` class. Set it to `""` for all classes, or use `command: 2`.
- With `upload.require_tracked: true` (the default) detections without a `track_id` are skipped, so tracking must be on.
- **Did the stack restart since you enabled it?** Runtime settings are not persisted — see the note under **Runtime Control**. The give-away is `SupabaseUploader initialized` in the log with no `uploader enabled` after it.
- A missing table or bucket shows up as an HTTP error in the node log: run `sh supabase/run.sh migrate`.

## Credits

This project uses **YOLO models and APIs from Ultralytics**.
- Ultralytics YOLO: https://github.com/ultralytics/ultralytics
- © Ultralytics, licensed under the AGPL-3.0 License

## License Notice

This package, like the rest of the BotBrain software, is licensed under
**AGPL-3.0** — see the repository [LICENSE](../../../LICENSE) and
[LICENSING.md](../../../docs/LICENSING.md).

It uses Ultralytics YOLO, which is also AGPL-3.0. This repository does not
include Ultralytics source code; it depends on the `ultralytics` Python package.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../../../docs/images/brand/icon.png" width="110">
</p>
