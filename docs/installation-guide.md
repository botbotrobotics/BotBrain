<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">BotBrain Workspace Installation Guide</h1>

<p align="center"><b>Step-by-step guide to the <code>install.sh</code> wizard</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/Platform-Ubuntu_22.04-orange" alt="Ubuntu 22.04">
  <img src="https://img.shields.io/badge/Docker-Compose-2496ED?logo=docker&logoColor=white" alt="Docker Compose">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

This guide walks you through each step of the BotBrain installation process, explaining what information is needed and how to obtain it.

It covers the wizard launched by `sudo ./utils/install.sh` — which is also what
the one-line `get-botbrain.sh` installer runs at the end.

---

## Table of Contents

- [Navigating the Installer](#navigating-the-installer)
- [1. Welcome Screen](#1-welcome-screen)
- [2. Robot Model Selection](#2-robot-model-selection)
- [Network Interfaces (auto-detected)](#network-interfaces-auto-detected)
- [3. Wi-Fi Credentials](#3-wi-fi-credentials)
- [4. Supabase Configuration](#4-supabase-configuration)
- [5. Front Camera Serial Number](#5-front-camera-serial-number)
- [6. Rear Camera Serial Number](#6-rear-camera-serial-number)
- [7. Installation Confirmation](#7-installation-confirmation)
- [8. Installation Progress](#8-installation-progress)
- [Troubleshooting: Common Errors](#troubleshooting-common-errors)
- [Summary](#summary)

---

## Navigating the Installer

The installer is a step-by-step wizard. Each page shows up to three buttons, always in the same position so you can navigate confidently:

- **Back** (left) — return to the previous page to correct a value. The field is reopened so you can type a fresh, correct entry.
- **Next** (center) — confirm the current page and advance. This is the focused button, so pressing **Enter** advances.
- **Exit** (right) — abort the installation.

Two pages are slightly different:

- The **Welcome** screen has only **Exit** (left) and **Continue** (right).
- The final **Confirmation** screen replaces **Next** with **Install** (center).

> ℹ️ **Note**
>
> Nothing you enter in the wizard is written to disk until you press **Install** on the confirmation screen, so you can move **Back** and **Next** freely without leaving partial configuration behind. The host prerequisites are the exception: `jetson-stats`, the DDS socket buffers and the power mode are applied as soon as the installer starts, before the first screen.

---

## 1. Welcome Screen

<p align="center">
  <img src="images/installation/main_script/01-welcome-screen.png" alt="Welcome Screen">
</p>

**What to do:**
- Press **Continue** to start the installation wizard
- Press **Exit** (or ESC) to cancel

If the Jetson is not on JetPack 6 (L4T R36), this screen also shows a warning: the installation completes, but YOLO and jtop will not work. Flash JetPack 6.2 before installing.

---

## 2. Robot Model Selection

Select the robot model you're using for this workspace.

<p align="center">
  <img src="images/installation/main_script/02-robot-model-selection.png" alt="Robot Model Selection">
</p>

**Available options:**

| Option | Robot |
|:---:|---|
| `go2` | 🐕 Unitree Go2 |
| `go2w` | 🐕 Unitree Go2W |
| `g1` | 🤖 Unitree G1 |
| `tita` | 🛞 Tita |
| `other` | 🛠️ Custom robot |

**How to choose:**
- Select the model that matches your physical robot
- If your robot is not listed, select **other** and you'll be prompted to enter a custom name

**If you select "other":**

<p align="center">
  <img src="images/installation/main_script/02b-custom-robot-model.png" alt="Custom Robot Model">
</p>

Enter your custom robot model name. The installer accepts it as typed, so make sure it matches the corresponding `<model>_pkg` package in the workspace.

**If you select "tita":**

<p align="center">
  <img src="images/installation/main_script/02c-tita-namespace.png" alt="Tita Namespace">
</p>

You'll be asked for the Tita namespace, which is used for robot-specific communication.

**How to obtain:**
- Check the published topics of your Tita

---

## Network Interfaces (auto-detected)

The network interfaces are no longer asked in the wizard — the installer detects them automatically:

- **Network interface (ROS2/DDS)** — the physical Ethernet port, detected from the system's device list. It is found even if no cable is connected at installation time (the robot may be plugged in later), and a port with an active link is preferred when there is more than one. It is written into `cyclonedds_config.xml` and `robot_config.yaml`.
- **Wi-Fi interface** — the first wireless-capable device, written into `robot_config.yaml`.

Both detected values are shown on the confirmation page before anything is written. Only if detection fails (no matching device found) does the installer ask you to type the interface name manually:

<table align="center">
  <tr>
    <td align="center">
      <img src="images/installation/main_script/fallback-network-interface.png" alt="Network Interface Fallback" width="400"><br>
      <sub>Network interface</sub>
    </td>
    <td align="center">
      <img src="images/installation/main_script/fallback-wifi-interface.png" alt="Wi-Fi Interface Fallback" width="400"><br>
      <sub>Wi-Fi interface</sub>
    </td>
  </tr>
</table>

If you see one of these screens, type the interface name as shown by `ip link` (for example `eth0` or `enP8p1s0` for the network interface, `wlan0` or `wlP1p1s0` for Wi-Fi).

---

## 3. Wi-Fi Credentials

Enter the default Wi-Fi network credentials for automatic connection.

<p align="center">
  <img src="images/installation/main_script/03-wifi-credentials.png" alt="Wi-Fi Credentials">
</p>

**What to enter:**
- **SSID**: The name of your Wi-Fi network
- **Password**: The password for your Wi-Fi network

**Where to find:**
- Check your router settings
- Look at your router label

> ❗ **Important**
>
> - These credentials are stored in the robot configuration file
> - Used for automatic Wi-Fi connection on boot
> - Make sure to enter the exact SSID (case-sensitive)

---

## 4. Supabase Configuration

Choose how the local Supabase backend is installed.

<p align="center">
  <img src="images/installation/main_script/04-supabase-installation-type.png" alt="Supabase Installation Type">
</p>

**What is this:**
- Supabase provides the database and file storage for the web dashboard, and the endpoint `bot_yolo` uploads detections through
- The dashboard has no login — it runs as a single local user — so the backend is meant for the robot's own network (see [Security model](../supabase/README.md#security-model-one-local-user-no-rls))
- A **local, self-hosted** stack is installed on this machine (from `supabase/`) — no cloud account is needed
- Every secret and API key is generated automatically

**Your options:**
- **Default installation (recommended)** — standard ports and URLs
- **Custom** — override ports, URLs and the Studio dashboard username

**If you choose "Custom"**, a form appears; leaving a field blank keeps its default:

<p align="center">
  <img src="images/installation/main_script/04b-supabase-custom-configuration.png" alt="Supabase Custom Configuration">
</p>

| Field | Default |
|-------|---------|
| API port (Kong HTTP) | `8000` |
| API TLS port (Kong HTTPS) | `8443` |
| Postgres port | `5432` |
| Public URL | `http://localhost:8000` |
| Site URL | the web server address |
| Dashboard username | `supabase` |

**What gets configured:**
- Creates `supabase/.env` with freshly generated secrets (JWT secret, API keys, passwords)
- Creates the root `.env` with the generated anon key, used by `docker-compose.yaml` for the web server
- Enables and starts `supabase.service`, then applies the schema from `supabase/migrations/`

See [supabase/README.md](../supabase/README.md) for how to operate, inspect or
reset the backend afterwards, and `sh supabase/run.sh secrets` to print the
generated keys and passwords.

---

## 5. Front Camera Serial Number

Enter the serial number of your front-facing RealSense camera.

<p align="center">
  <img src="images/installation/main_script/05-front-camera-serial.png" alt="Front Camera Serial Number">
</p>

There is **no camera model to select** — the `realsense2_camera` driver auto-detects the model (D435, D455, …) directly from the connected device. You only provide the serial number.

Leave the field **empty** if there is no front camera (the front camera simply won't be launched).

**How to find the serial number:**

**1.** Check the camera's physical label on its bottom part

or

**2.** Using the RealSense SDK:
```bash
rs-enumerate-devices
```

This will display all connected RealSense cameras with their serial numbers.

**Alternative methods:**
- Look in the camera's documentation
- Use the Intel RealSense Viewer application

---

## 6. Rear Camera Serial Number

Enter the serial number of your rear-facing RealSense camera.

<p align="center">
  <img src="images/installation/main_script/06-rear-camera-serial.png" alt="Rear Camera Serial Number">
</p>

As with the front camera, there is **no model to select**. Leave the field **empty** if there is no rear camera.

**How to find the serial number:**
- Same process as the front camera

---

## 7. Installation Confirmation

Review your configuration before proceeding with the installation.

<p align="center">
  <img src="images/installation/main_script/07-installation-confirmation.png" alt="Installation Confirmation">
</p>

**What this shows:**
- Summary of all your configuration choices (robot model, auto-detected network/Wi-Fi interfaces, Wi-Fi SSID, Supabase backend, front and rear camera serial numbers)
- List of installation tasks that will be performed

**Buttons:**
- **Back** (left) — return to the previous pages to review or change any value
- **Install** (center) — write the configuration and start the installation
- **Exit** (right) — abort without making changes

**What happens when you press Install:**

The configuration is written first — `robot_config.yaml`, `cyclonedds_config.xml`
and the root `.env` — and then the seven installation tasks run, in this order:

1. **Pull Docker images** — downloads the required container images
2. **Setup botbrain.service** — configures and enables the main robot service
3. **Setup web_server.service** — configures and enables the web interface service
4. **Setup supabase.service** — configures and enables the backend service
5. **Setup clock guard** — configures and enables `clock_guard.service` and `clock_save.timer`
6. **Install and configure Supabase** — generates the secrets, starts the backend and applies the database schema
7. **Start builder services** — runs `builder_base`, `builder_yolo`, and `web_server_builder`

These are the seven tasks shown on the progress screen in the next step.

> ❗ **Important**
>
> - This process may take several minutes depending on your internet connection
> - Docker images can be several GB in size
> - Make sure you have sufficient disk space
> - The process cannot be paused once started

---

## 8. Installation Progress

Track the installation progress as each task completes.

<p align="center">
  <img src="images/installation/main_script/08-installation-progress.png" alt="Installation Progress">
</p>

**Progress indicators:**

| Indicator | Meaning |
|:---:|---|
| **✓** | Task completed successfully |
| **.** / **..** / **...** (animated) | Task currently in progress |
| **Blank** | Task not yet started |

**Upon completion:**

<p align="center">
  <img src="images/installation/main_script/09-installation-complete.png" alt="Installation Complete">
</p>

**What happens next:**
- All configuration files are updated
- Services are enabled and ready to start
- Builder containers have finished building the workspace

**Board telemetry (`jetson-stats`):**

Before the wizard appears, the installer pins `jetson-stats==4.3.2` on the host
and registers `jtop.service` with systemd by hand (pip doesn't do this itself),
waiting up to 15 s for `/run/jtop.sock` to appear — that's what the
containerised `bot_jetson_stats` node connects to. If it doesn't show up, the
installer still finishes and flags it in the closing summary; the robot works,
but `bot_jetson_stats` stays `unconfigured` with no board telemetry.

**Power mode:** the installer also switches the Jetson to its highest-performance
power mode (`MAXN_SUPER`, or `MAXN` on boards without it) with `nvpmodel`. Boards
without such a mode are left unchanged; the closing summary shows which applies.

**Post-installation:**
- Reboot the system — the services start automatically on boot
- **First boot takes longer than later ones.** `botbrain.service` waits for a
  default route before starting, and `robot_select.sh` waits up to 60 s for the
  configured `network_interface` to get an IPv4 address. It then force-recreates
  the ROS containers (`docker compose rm -sf` followed by `up -d`) on every boot,
  so they always come up against the current configuration
- **The default route comes from the robot's network.** On the first boot,
  `robot_select.sh` gives the robot's Ethernet connection a static address and a
  gateway, so from then on the stack starts as soon as the robot is connected, with
  or without Wi-Fi. The first boot itself needs a network with a gateway, such as
  the Wi-Fi used for the installation
- **The clock is set before Docker starts.** `clock_guard.service` restores the
  last saved time and waits up to 30 s for NTP. With internet this takes a few
  seconds; without it, the stack starts about 30 s later on the time the robot was
  last powered off, and the next boot with internet corrects it
- You can manage them manually with:
  ```bash
  sudo systemctl start botbrain.service
  sudo systemctl start web_server.service
  sudo systemctl start supabase.service
  ```
- Check service status with:
  ```bash
  sudo systemctl status botbrain.service
  sudo systemctl status web_server.service
  sudo systemctl status supabase.service
  ```

**Linking the robot:** nothing to do. On the first boot after the install, `supabase.service` adds the robot to the dashboard's **Fleet** page, named after its model, and issues it the API key `bot_yolo` uses to upload detections — see [Robot detection uploads](../supabase/README.md#robot-detection-uploads-bot_yolo). Open the Fleet page from any device on the network and connect to it.

---

## Troubleshooting: Common Errors

If something goes wrong during installation, an **"Installation Error"** screen appears telling you what failed. Every one of these stops the installer immediately — press **OK**, fix the issue below, and run `sudo ./utils/install.sh` again. Nothing you configured is lost; the wizard just starts over.

The full log of everything the installer did is always at:
```bash
cat /tmp/install_log.txt
```

---

### "docker-compose.yaml file not found in the current directory"

<p align="center">
  <img src="images/installation/main_script/error-docker-compose-not-found.png" alt="Error: docker-compose.yaml not found">
</p>

**What happened:** the installer can't find `docker-compose.yaml` in the repository root.

**Likely fix:** your download of the repository is incomplete. Re-download or `git pull` it and try again.

---

### "Failed to pull Docker images"

<p align="center">
  <img src="images/installation/main_script/error-docker-pull-failed.png" alt="Error: Docker pull failed">
</p>

**What happened:** Docker couldn't download the container images.

**Likely fix:** check your internet connection and that Docker is running (`sudo systemctl status docker`), then try again.

---

### "utils/systemd/botbrain.service file not found in the repository"

<p align="center">
  <img src="images/installation/main_script/error-botbrain-service-file-missing.png" alt="Error: botbrain.service file missing">
</p>

**What happened:** a file the installer needs (`utils/systemd/botbrain.service`) is missing from your copy of the repository.

**Likely fix:** your download of the repository is incomplete. Re-download or `git pull` it and try again.

---

### "Failed to set up botbrain.service"

<p align="center">
  <img src="images/installation/main_script/error-botbrain-service-enable-failed.png" alt="Error: botbrain.service setup failed">
</p>

**What happened:** the file exists, but the system couldn't register it as a service.

**Likely fix:** make sure you ran the installer with `sudo`, then check `sudo systemctl status botbrain.service` for the specific reason.

---

### "utils/systemd/web_server.service file not found in the repository"

<p align="center">
  <img src="images/installation/main_script/error-web-server-service-file-missing.png" alt="Error: web_server.service file missing">
</p>

**What happened:** same as above, but for the dashboard's web server file.

**Likely fix:** same as above — re-download the repository.

---

### "Failed to set up web_server.service"

<p align="center">
  <img src="images/installation/main_script/error-web-server-service-enable-failed.png" alt="Error: web_server.service setup failed">
</p>

**What happened:** same as "Failed to set up botbrain.service", but for the web server.

**Likely fix:** run with `sudo`, then check `sudo systemctl status web_server.service`.

---

### "utils/systemd/supabase.service file not found in the repository"

<p align="center">
  <img src="images/installation/main_script/error-supabase-service-file-missing.png" alt="Error: supabase.service file missing">
</p>

**What happened:** same as above, but for the Supabase backend service file.

**Likely fix:** same as above — re-download the repository.

---

### "Failed to set up supabase.service"

<p align="center">
  <img src="images/installation/main_script/error-supabase-service-enable-failed.png" alt="Error: supabase.service setup failed">
</p>

**What happened:** same as "Failed to set up botbrain.service", but for the Supabase backend.

**Likely fix:** run with `sudo`, then check `sudo systemctl status supabase.service`.

---

### "utils/systemd/clock_guard.service, clock_save.service or clock_save.timer not found in the repository"

<p align="center">
  <img src="images/installation/main_script/error-clock-guard-file-missing.png" alt="Error: clock guard files missing">
</p>

**What happened:** same as above, but for the clock guard unit files.

**Likely fix:** same as above — re-download the repository.

---

### "Failed to set up the clock guard"

<p align="center">
  <img src="images/installation/main_script/error-clock-guard-enable-failed.png" alt="Error: clock guard setup failed">
</p>

**What happened:** same as "Failed to set up botbrain.service", but for the clock guard.

**Likely fix:** run with `sudo`, then check `sudo systemctl status clock_guard.service clock_save.timer`.

---

### "Failed to set up the local Supabase backend"

<p align="center">
  <img src="images/installation/main_script/error-supabase-backend-setup-failed.png" alt="Error: Supabase backend setup failed">
</p>

**What happened:** the step that generates Supabase's secrets and downloads its images failed.

**Likely fix:** usually a Docker or internet problem — check both are working, then run the installer again.

---

### "Supabase setup did not produce an ANON_KEY"

<p align="center">
  <img src="images/installation/main_script/error-supabase-anon-key-missing.png" alt="Error: ANON_KEY missing">
</p>

**What happened:** Supabase's setup ran, but didn't generate the API key the dashboard needs.

**Likely fix:** this usually means a previous install was interrupted midway. Ask for support before deleting anything — `supabase/.env` may hold secrets from a partial setup that are worth checking first.

---

### "Failed to start supabase.service"

<p align="center">
  <img src="images/installation/main_script/error-supabase-service-start-failed.png" alt="Error: supabase.service start failed">
</p>

**What happened:** the Supabase backend service was enabled but wouldn't start.

**Likely fix:** check `sudo journalctl -u supabase.service` for the specific reason.

---

### "Failed to apply the Supabase database schema"

<p align="center">
  <img src="images/installation/main_script/error-supabase-migration-failed.png" alt="Error: database schema failed">
</p>

**What happened:** Supabase started, but the BotBrain database tables couldn't be created.

**Likely fix:** confirm the backend is really running with `sh supabase/run.sh status`, then retry with `sh supabase/run.sh migrate`.

---

### "jtop.service: NOT ACTIVE" in the closing summary

The installer could not get `jtop.service` running, so `/run/jtop.sock` does not
exist and `bot_jetson_stats` will stay `unconfigured`. Everything else works.

The summary prints the recovery commands; in short:

```bash
# Is it installed at all?
pip3 show jetson-stats

# Find the unit pip dropped and register it by hand
ls /usr/local/jetson_stats/jtop.service
sudo cp /usr/local/jetson_stats/jtop.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now jtop.service

# The socket is what actually matters
ls -l /run/jtop.sock
```

Then restart the node: `docker compose restart jetson_stats`.

---

### "Failed to start builder services"

<p align="center">
  <img src="images/installation/main_script/error-builder-services-start-failed.png" alt="Error: builder services start failed">
</p>

**What happened:** Docker couldn't even launch the containers that build the robot workspace.

**Likely fix:** check Docker is running and you have enough free disk space. The
builders run with Docker's `nvidia` runtime, so also check it is registered:
```bash
docker info | grep -i nvidia
```
If nothing is printed, register it (the NVIDIA Container Toolkit ships with JetPack)
and try again:
```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

---

### "One or more builder services failed during build"

<p align="center">
  <img src="images/installation/main_script/error-builder-services-build-failed.png" alt="Error: builder services build failed">
</p>

**What happened:** the build itself (compiling the robot software) hit an error.

**Likely fix:** check the detailed build output with:
```bash
docker logs builder_base
docker logs builder_yolo
docker logs web_server_builder
```

---

## Summary

This installation guide covers all the steps needed to configure and install your
BotBrain workspace. If an error screen shows up along the way, see
[Troubleshooting: Common Errors](#troubleshooting-common-errors) above.

After the reboot, open the dashboard. There is no sign-up: it runs as a single
local user, and on the first boot the robot links itself to it and shows up on the
**Fleet** page, ready to connect, with no further steps.
See [After the Reboot](../README.md#3-after-the-reboot) in the main README for
the dashboard address and the rest of the first-run flow.

Make sure to fill in all required information accurately to ensure a successful installation.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="images/brand/icon.png" width="110">
</p>
