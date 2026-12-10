<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  一个大脑，任意机器人。
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-官网-000?logo=vercel&logoColor=white" alt="官网"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<h1 align="center">BotBrain ROS2 工作空间</h1>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Ubuntu_22.04-orange" alt="Ubuntu 22.04">
</p>

<p align="center">
  <a href="../../../botbrain_ws/README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-green" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

## 概述

**BotBrain 工作空间**是一个模块化、开源的 ROS2 框架，用于机器人的自主控制、导航和定位。它采用与机器人无关的架构设计，可在多个平台上快速开发和部署先进的机器人应用。

**主要特性：**
- 🤖 **多机器人支持**：单一代码库支持 Go2、Go2-W、G1、Tita 和自定义机器人
- 🗺️ **视觉与 LiDAR SLAM**：基于 RTABMap 的定位，支持双摄像头，G1 上则使用 LiDAR
- 🎮 **多种控制模式**：Web 界面和自主导航
- 👁️ **AI 视觉**：YOLO26 目标检测
- 🐳 **Docker 就绪**：支持 GPU 加速的容器化部署
- 🔄 **生命周期管理**：强健的节点编排和故障恢复


## 目录

- [硬件要求](#硬件要求)
- [快速开始](#快速开始)
- [仓库结构](#仓库结构)
- [创建自定义机器人包](#创建自定义机器人包)
- [包概述](#包概述)
- [Docker 服务](#docker-服务)
- [配置](#配置)

## 硬件要求

### 支持的机器人平台
- **Unitree Go2**
- **Unitree Go2-W**
- **Unitree G1**
- **Tita**
- **自定义机器人** - 请参阅[自定义机器人包指南](#创建自定义机器人包)

### 必需硬件
- **机器人平台**：上述支持的机器人之一
- **机载计算机**：
  - Nvidia Jetson Orin 系列或更新版本
- **传感器**：
  - Intel RealSense 摄像头（用于视觉 SLAM）
  - LiDAR（用于基于 LiDAR 的 SLAM）
- **网络**：
  - 与机器人的以太网连接
  - Wi-Fi 适配器（用于远程控制）

## 快速开始

### 使用 Docker Compose 启动

容器化部署请在**仓库根目录**下执行以下命令（`docker-compose.yaml` 就在那里）：

```bash
# 像系统开机时那样拉起机器人栈
sudo systemctl start botbrain.service

# 或者手动启动同样这些服务
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# 调试时只启动一部分
docker compose up -d state_machine bringup

# 查看日志
docker compose logs -f bringup

# 停止
sudo systemctl stop botbrain.service
```

> ⚠️ **警告**
>
> **务必传入服务列表。** compose 文件没有声明 `profiles`，因此不带参数的
> `docker compose up -d` 会启动全部 17 个服务 —— 包括 `base` 和 `yolo_base`
> 模板、三个 builder、开发容器，以及争用同一端口的开发版和生产版 Web 服务器。

### 验证系统正在运行

ROS 运行在容器内，而不是宿主机上：

```bash
# 检查活动节点
docker compose exec bringup bash -lc "ros2 node list"

# 检查话题
docker compose exec bringup bash -lc "ros2 topic list"
```

### 开发容器

如果你想使用相同的 Docker 镜像进行开发，而不创建新服务，可以运行交互式开发容器：

```bash
# 启动开发容器
docker compose up dev -d

# 打开交互式终端
docker compose exec dev bash
```

交互式终端打开后，你可以用它来创建、编译和运行尚未集成到 Docker 服务中的新功能。

## 仓库结构

```
botbrain_ws/
├── README.md                          # 本文件
├── robot_config.yaml                  # 主配置文件
├── robot_select.sh                    # 开机时读取 robot_model 并 source 机器人的 setup 脚本
├── cyclonedds_config.xml              # DDS 配置（由 install.sh 生成）
│
└── src/                               # ROS 2 包
    │
    ├── Core System Packages
    │   ├── bot_bringup/               # 主启动协调与 twist mux
    │   ├── bot_custom_interfaces/     # 自定义消息、服务和动作
    │   └── bot_state_machine/         # 生命周期与状态管理
    │
    ├── Navigation & Localization
    │   ├── bot_localization/          # RTABMap SLAM（视觉与 LiDAR）
    │   └── bot_navigation/            # Nav2 导航栈
    │
    ├── Perception
    │   └── bot_yolo/                  # YOLO 目标检测
    │
    ├── Monitoring
    │   └── bot_jetson_stats/          # Jetson 硬件监控
    │
    └── Robot-Specific Packages
        ├── go2_pkg/                   # Unitree Go2 硬件接口
        ├── go2w_pkg/                  # Unitree Go2W 硬件接口
        ├── g1_pkg/                    # Unitree G1 硬件接口
        ├── tita_pkg/                  # Tita 硬件接口
        └── your_robot_pkg/            # 你的自定义机器人（见下方指南）
```

## 创建自定义机器人包

要添加对新机器人平台的支持，请以 [go2_pkg](../../../botbrain_ws/src/go2_pkg) 为参考，按照本指南操作。

> ℹ️ **说明**
>
> go2_pkg 包通过 ROS 2 话题与 Unitree Go2 机器人通信（订阅 Unitree 的原生 ROS 2 话题并以 BotBrain 格式重新发布）。你的自定义机器人包可以使用基于话题的通信、直接的硬件 API 或 SDK 接口，具体取决于你机器人的架构。其目的是在 botbrain_ws 的各个包与机器人之间建立一个标准接口。

### 必需的包结构

你的自定义机器人包必须遵循以下命名约定，才能与所有包配合工作：`{robot_model}_pkg`

```
{robot_model}_pkg/
├── package.xml                        # ROS 2 包清单
├── CMakeLists.txt                     # 构建配置
├── README.md                          # 包文档
├── launch/
│   └── robot_interface.launch.py     # 必需：主接口启动文件
├── config/
│   └── nav2_params.yaml               # 必需：导航参数
├── scripts/
│   └── robot_node.py                  # 必需（Python）：硬件接口节点
│                                      #   -- 若用 C++ 编写则为 src/ + include/
├── xacro/
│   └── robot.xacro                    # 必需：机器人模型（或 urdf/robot.urdf）
├── maps/                              # 必需：RTAB-Map 数据库及其
│                                      #   .pgm/.yaml 配对文件的写入位置
├── meshes/
│   └── *.dae, *.stl                   # 视觉和碰撞网格
└── {robot_model}_setup.bash           # 必需：每次开机时被 source
```

### 分步指南

#### 1. 创建新的 ROS 2 包

使用 ROS 2 工具创建包结构（如果你的宿主机上没有安装 ROS 2，可以在开发容器中完成）：

```bash
cd src/
ros2 pkg create {robot_model}_pkg --build-type ament_cmake --dependencies rclcpp rclpy 
cd {robot_model}_pkg
```

创建必需的目录：
```bash
mkdir -p launch config scripts xacro meshes maps
```

#### 2. 配置 package.xml

编辑 `package.xml` 并添加必需的依赖项：
- 将 `bot_custom_interfaces` 添加为依赖项
- 更新包名称、版本、描述和维护者信息
- 确保包含所有传感器消息依赖项

#### 3. 配置 CMakeLists.txt

更新构建配置以安装所有包资源：
- 安装 launch 文件目录
- 安装 config 目录
- 将脚本安装为可执行文件
- 安装 xacro、urdf 和 meshes 目录

#### 4. 创建硬件接口启动文件

**关键**：创建 `launch/robot_interface.launch.py`（必须使用此确切名称）

此启动文件必须：
- 在根命名空间中，将你的硬件接口作为名为 `robot_node` 的 `LifecycleNode` 启动
- 使用你的机器人描述启动 `robot_state_publisher`
- 使用 `launch_ros.actions` 中的 `LifecycleNode`

参考：请参阅 [go2_pkg/launch/robot_interface.launch.py](../../../botbrain_ws/src/go2_pkg/launch/robot_interface.launch.py)。

#### 5. 实现硬件接口节点

**创建一个名为 `robot_node` 的生命周期节点**，它既读取传感器数据又接受命令。
四款受支持的机器人都遵循这一形式 —— 早期版本的 BotBrain 将读写拆分为两个节点，
这种拆分已不复存在。

此生命周期节点必须：
- 初始化为名为 `robot_node` 的 `LifecycleNode`
- 实现生命周期回调：`on_configure`、`on_activate`、`on_deactivate`、`on_cleanup`
- 在 `on_configure` 中：创建里程计、IMU、关节状态和电池的发布者，以及 `cmd_vel_out` 的订阅者
- 在 `on_activate` 中：启动数据读取循环并开始转发速度命令
- 在 `on_deactivate` 中：发送停止命令（零速度）并停止发布，同时保持连接打开
- 在 `on_cleanup` 中：关闭硬件连接并释放资源
- 可选：实现机器人特定的服务（模式切换、紧急停止、灯光）

请在**根命名空间**中发布 —— `odom`、`imu/data`、`joint_states`、`battery` ——
并让 `prefix`（如果你支持它）仅作用于 TF 的 frame id。`bot_navigation` 和
仪表盘都期望不带前缀的名称。

值得加一个 `cmd_vel` 看门狗：如果机器人正在移动时 `cmd_vel_out` 陷入静默，
应当刹停底盘，而不是让最后一条命令继续生效。四个 in-tree 包都这么做。

参考：[tita_pkg/scripts/robot_node.py](../../../botbrain_ws/src/tita_pkg/scripts/robot_node.py)
为完整的 Python 实现，或 `go2_pkg`、`go2w_pkg` 和 `g1_pkg` 为 C++ 等价实现
（[src/robot.cpp](../../../botbrain_ws/src/go2_pkg/src/robot.cpp) + [src/robot_node.cpp](../../../botbrain_ws/src/go2_pkg/src/robot_node.cpp)
+ [include/robot.hpp](../../../botbrain_ws/src/go2_pkg/include/robot.hpp)）。两种语言都可以。

#### 6. 创建导航参数

根据你机器人的规格创建 `config/nav2_params.yaml`。请参阅 [Nav2 文档](https://docs.nav2.org/) 作为参考。

你需要在节点配置部分添加通配符。请参阅 [go2_pkg/config/nav2_params.yaml](../../../botbrain_ws/src/go2_pkg/config/nav2_params.yaml)。

#### 7. 创建机器人描述（XACRO）

使用你的机器人模型创建 `xacro/robot.xacro`（或 `urdf/robot.urdf`）：

你的 XACRO 文件应定义：
- `base_link` 作为机器人主体的主链接
- `interface_link` 作为机器人和 BotBrain 之间的接口部分
- 所有机器人关节和链接（腿、臂等）
- 传感器链接（摄像头、LiDAR、IMU）
- 用于 RViz 可视化的视觉网格
- 用于导航的碰撞网格
- 关节限制和动力学
- 惯性属性

参考：请参阅 [go2_pkg/xacro/robot.xacro](../../../botbrain_ws/src/go2_pkg/xacro/robot.xacro)。

#### 8. 创建 Setup 脚本

**关键**：在你的包根目录创建 `{robot_model}_setup.bash`（名称必须精确一致）。

每次开机时，`botbrain_ws/robot_select.sh` 会从 `robot_config.yaml` 读取
`robot_model`，拼出路径 `src/{robot_model}_pkg/{robot_model}_setup.bash` 并
`source` 它。这是你在任何容器启动之前准备宿主机的唯一钩子，也是 in-tree 包配置
连接机器人的网络接口的地方：它们从 `robot_config.yaml` 读取 `network_interface`，
在 Unitree 的包中还会通过 `nmcli` 给该接口分配机器人子网上的静态 IP。容器的
DDS 已由 `docker-compose.yaml` 配置好。

**如果缺少这个文件，栈仍会启动，但网络接口不会被配置**，机器人因此无法连通。
除了开机日志里的一行警告之外没有任何报错，这使得该问题排查起来很慢。如果你的
机器人不需要任何宿主机端设置，也请照样提供这个文件，留空即可。

参考：请参阅 [go2_pkg/go2_setup.bash](../../../botbrain_ws/src/go2_pkg/go2_setup.bash)。

#### 9. 配置工作空间

更新工作空间的 `robot_config.yaml`（可以通过 install.sh 完成）：

```yaml
robot_configuration:
  robot_model: ""                      # 必须与包名（不含 "_pkg"）一致
  serial_number: ""                    # 机器人序列号（可选）
  network_interface: ""                # 连接机器人的网络接口
  default_map: "dummy.db"              # {robot_model}_pkg/maps/ 下的地图数据库（之后可更改）
  camera_serial_number:                # 某一侧为 '' 表示该侧没有相机
    front: ''
    back: ''
```

**所有**机器人型号的相机序列号都从这里读取：`realsense.launch.py` 会为每个填写了
序列号的方向启动一个驱动。

**重要**：`robot_model` 字段必须与包名一致，但**不含** `_pkg` 后缀：
- 包名：`your_robot_pkg`
- robot_model：`your_robot`

#### 10. 编译和测试

colcon 的 install space 是一份**拷贝**，不是符号链接：在 `src/` 下的任何改动，
在重新编译该包之前都不会传到正在运行的节点。

在开发容器内（`docker compose up dev -d && docker compose exec dev bash`）：

```bash
# 编译你的包
cd /botbrain_ws
colcon build --packages-select your_robot_pkg

# source 工作空间
source install/setup.bash

# 单独测试硬件接口
ros2 launch your_robot_pkg robot_interface.launch.py

# 在其之上加入 twist_mux（bringup.launch.py 只做这些）
ros2 launch bot_bringup bringup.launch.py
```

`bringup.launch.py` 并不是整个栈 —— 它只启动你的机器人接口和 `twist_mux`，
仅此而已。定位、导航、YOLO 以及仪表盘所连接的 rosbridge 都是独立的 compose
服务；用 `sudo systemctl start botbrain.service` 启动真正的系统，或按
[快速开始](#快速开始)中的服务列表手动启动。

或者从仓库根目录一次性执行，无需打开 shell：

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select your_robot_pkg"
sudo systemctl restart botbrain.service
```

修改 `bot_custom_interfaces` 会使所有依赖它的包失效 —— 用
`docker compose up builder_base` 全部重新编译（先把你的包加入 `docker-compose.yaml`
中 `builder_base` 的列表）。

### 包集成点

BotBrain 系统将根据以下约定自动查找并使用你的包：

1. **包名称**：`{robot_model}_pkg` 格式
2. **启动文件**：`launch/robot_interface.launch.py`（必须使用此确切名称）
3. **导航配置**：`config/nav2_params.yaml`（由 bot_navigation 使用）
4. **描述文件**：`xacro/robot.xacro` 或 `urdf/robot.urdf` —— 每个机器人包自带模型，并从各自的 `robot_interface.launch.py` 启动 `robot_state_publisher`
5. **地图**：`maps/` —— `bot_localization` 会在 `src/{robot_model}_pkg/maps/` 中查找 `default_map` 指定的 RTAB-Map 数据库，并在其旁写入对应的 `.pgm`/`.yaml`
6. **Setup 脚本**：包根目录下的 `{robot_model}_setup.bash`，每次开机时由 `robot_select.sh` source

### 你的包必须提供的话题

为实现完整集成，你的硬件接口必须发布：

| 话题 | 消息类型 | 描述 |
|-------|--------------|-------------|
| `odom` | nav_msgs/Odometry | 机器人里程计 |
| `imu/data` | sensor_msgs/Imu | IMU 数据 |
| `joint_states` | sensor_msgs/JointState | 关节位置/速度 |
| `battery` | sensor_msgs/BatteryState | 电池状态，显示在仪表盘上 |

不强制任何频率。作为参考，`go2_pkg`、`go2w_pkg` 和 `g1_pkg` 用单个 20 Hz
定时器发布上述全部话题，而 `tita_pkg` 则在消息从机器人到达时逐条重新发布。按你的
硬件能承受的来即可 —— Nav2 在意的是 `odom` 和 TF 的连续性，而不是某个特定频率。

并订阅：

| 话题 | 消息类型 | 描述 |
|-------|--------------|-------------|
| `cmd_vel_out` | geometry_msgs/Twist | 来自 twist_mux 的速度命令 |

### 必需的变换

你的节点必须广播 **`odom` → `base_link`**。没有它 Nav2 无法规划，而
`bot_localization` 会在其之上发布 `map` → `odom` 来补全这条链。运动学树的其余
部分来自 `robot_state_publisher`，由你的 `robot_interface.launch.py` 依据你的
描述启动。

如果你的机器人没有绝对位置来源，也请用手头有的数据照样广播这个变换，哪怕只是
零位置加上 IMU 的姿态，好让 `base_link` 有一个可以挂靠的父节点。


## 包概述

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">核心系统包</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_bringup"><b>bot_bringup</b></a> - 主启动协调、twist 多路复用器和系统编排 · <a href="../../../botbrain_ws/src/bot_bringup/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_state_machine"><b>bot_state_machine</b></a> - 生命周期管理、节点协调和系统状态控制 · <a href="../../../botbrain_ws/src/bot_state_machine/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_custom_interfaces"><b>bot_custom_interfaces</b></a> - 自定义 ROS 2 消息、服务和动作 · <a href="../../../botbrain_ws/src/bot_custom_interfaces/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">导航与定位</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_localization"><b>bot_localization</b></a> - RTABMap SLAM，支持视觉和 LiDAR 建图 · <a href="../../../botbrain_ws/src/bot_localization/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/bot_navigation"><b>bot_navigation</b></a> - Nav2 导航栈，采用与机器人无关的配置 · <a href="../../../botbrain_ws/src/bot_navigation/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">感知</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_yolo"><b>bot_yolo</b></a> - YOLO 目标检测，支持 TensorRT 加速 · <a href="../../../botbrain_ws/src/bot_yolo/README.md">README</a></li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">监控</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/bot_jetson_stats"><b>bot_jetson_stats</b></a> - Jetson 硬件监控（CPU、GPU、内存、温度）和 Wi-Fi 控制 · <a href="../../../botbrain_ws/src/bot_jetson_stats/README.md">README</a></li>
      </ul>
    </td>
  </tr>
  <tr>
    <td colspan="2" valign="top">
      <p align="center"><img src="../../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">机器人专用包</h3>
      <ul>
        <li><a href="../../../botbrain_ws/src/go2_pkg"><b>go2_pkg</b></a> - Unitree Go2 硬件接口和描述 · <a href="../../../botbrain_ws/src/go2_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/go2w_pkg"><b>go2w_pkg</b></a> - Unitree Go2W 硬件接口和描述 · <a href="../../../botbrain_ws/src/go2w_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/g1_pkg"><b>g1_pkg</b></a> - Unitree G1 硬件接口和描述 · <a href="../../../botbrain_ws/src/g1_pkg/README.md">README</a></li>
        <li><a href="../../../botbrain_ws/src/tita_pkg"><b>tita_pkg</b></a> - Tita 硬件接口和描述 · <a href="../../../botbrain_ws/src/tita_pkg/README.md">README</a></li>
      </ul>
    </td>
  </tr>
</table>

## Docker 服务

工作空间包含多个 Docker 服务用于容器化部署：

"启动晚于"一列表示这些服务预期的启动顺序，并非 Docker 强制的约束 ——
compose 未声明任何 `depends_on`，因此启动一个服务永远不会连带启动另一个。

| 服务 | 描述 | 自启动 | 启动晚于 |
|---------|-------------|------------|--------------|
| `dev` | 开发容器（交互式） | 否 | - |
| `builder_base` | 编译 `docker-compose.yaml` 中列出的包 | 否 | - |
| `state_machine` | 生命周期管理服务 | 是 | - |
| `bringup` | 机器人主 bringup | 是 | state_machine |
| `rosbridge` | 仪表盘所连接的 WebSocket 桥 | 是 | bringup |
| `localization` | RTABMap 定位 | 是 | bringup |
| `navigation` | Nav2 导航服务器 | 是 | localization |
| `yolo` | 目标检测服务 | 是 | bringup |
| `jetson_stats` | Jetson 硬件监控 | 是 | - |
| `builder_yolo` | 编译 bot_yolo 包 | 否 | - |

### Docker 使用

以下命令都在**仓库根目录**下执行：

```bash
# 拉起机器人栈
sudo systemctl start botbrain.service

# 或者手动启动同样这些服务 —— 始终传入服务列表
docker compose up -d bringup rosbridge localization navigation yolo jetson_stats state_machine

# 只启动一个服务。compose 没有声明 depends_on，因此不会
# 连带启动其他任何服务
docker compose up -d navigation

# 查看日志
docker compose logs -f bringup

# 停止
sudo systemctl stop botbrain.service
```

修改 `src/` 下的代码后，`docker compose build` 无事可做 —— 镜像来自 Docker Hub。
请重新构建工作空间：

```bash
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"
sudo systemctl restart botbrain.service
```

## 配置

### 主配置文件

[robot_config.yaml](../../../botbrain_ws/robot_config.yaml) 文件是中心配置点：

```yaml
robot_configuration:

  # 机器人类型 - 决定启动哪个硬件包
  robot_model: ""                   # 选项："go2"、"go2w"、"g1"、"tita"、"your_robot"

  # 机器人序列号（可选）
  serial_number: ""

  # 连接机器人的网络接口
  network_interface: ""             # 示例："eth0"、"eno1"

  # Tita：Tita 机器人的内部命名空间
  tita_namespace: ""                # 仅当 robot_model: "tita" 时使用

  # Wi-Fi 配置
  wifi_interface: ""                # Wi-Fi 接口名称（例如："wlan0"）
  wifi_ssid: ""                     # Wi-Fi 网络 SSID
  wifi_password: ""                 # Wi-Fi 网络密码

  # 默认地图数据库（位于 {robot_model}_pkg/maps/ 下）；之后可更改
  default_map: "dummy.db"
```

### 网络配置

工作空间使用 CycloneDDS 进行 ROS 2 通信。配置在 [cyclonedds_config.xml](../../../botbrain_ws/cyclonedds_config.xml)。

安装程序会根据 [robot_config.yaml](../../../botbrain_ws/robot_config.yaml) 中的 `network_interface` 生成该文件；如果之后更改了网络接口，请同时调整这两个文件。

### Systemd 自启动服务

[botbrain.service](../../../utils/systemd/botbrain.service) 文件启用开机自启动：

```bash
# 安装服务（由 utils/install.sh 完成）
sed "s|BOTBRAIN_WORKSPACE_PATH|$PWD|g" utils/systemd/botbrain.service | sudo tee /etc/systemd/system/botbrain.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable botbrain.service

# 手动控制
sudo systemctl start botbrain.service   # 立即启动
sudo systemctl stop botbrain.service    # 停止
sudo systemctl status botbrain.service  # 查看状态

# 查看日志
journalctl -u botbrain.service -f
```

### 添加新机器人支持

请参阅[创建自定义机器人包](#创建自定义机器人包)指南。我们非常欢迎添加新平台支持的贡献！

---

<p align="center">用 💜 在巴西制作</p>

<p align="right">
  <img src="../../images/brand/icon.png" width="110">
</p>
