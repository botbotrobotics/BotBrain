<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<p align="center">
  一个大脑，任意机器人。
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Next.js-15-black?logo=next.js" alt="Next.js 15">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
  <img src="https://img.shields.io/badge/Platform-Jetson-76B900?logo=nvidia" alt="Jetson">
</p>

<p align="center">
  <a href="https://botbot.bot"><img src="https://img.shields.io/badge/-官网-000?logo=vercel&logoColor=white" alt="官网"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/-Discord-5865F2?logo=discord&logoColor=white" alt="Discord"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/-LinkedIn-0A66C2?logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/-YouTube-FF0000?logo=youtube&logoColor=white" alt="YouTube"></a>
</p>

<p align="center">
  <a href="../../README.md"><img src="https://img.shields.io/badge/🇺🇸_English-blue" alt="English"></a>
  <a href="README_pt.md"><img src="https://img.shields.io/badge/🇧🇷_Português-blue" alt="Português"></a>
  <a href="README_fr.md"><img src="https://img.shields.io/badge/🇫🇷_Français-blue" alt="Français"></a>
  <a href="README_zh.md"><img src="https://img.shields.io/badge/🇨🇳_中文-green" alt="中文"></a>
  <a href="README_es.md"><img src="https://img.shields.io/badge/🇪🇸_Español-blue" alt="Español"></a>
</p>

# BotBrain 开源版 (BBOSS) <img src="../images/brand/bot_eyes.png" alt="🤖" width="50" style="vertical-align: middle;">

BotBrain 是一个开源的机器人大脑：一套模块化的软件和硬件，安装在 NVIDIA Jetson 上之后，就能通过一个 Web 仪表板对腿式或轮式 ROS 2 机器人进行遥操作、建图、自主导航、使用 YOLO 检测物体以及监控。一切都在机器人本机上运行，不依赖云端；可 3D 打印的外壳和支架让您可以轻松地把 BotBrain 安装到您的机器人上。

- **支持的机器人：** Unitree Go2 和 Go2-W、Unitree G1 和 DirectDrive Tita，或任何带有[专属包](../../botbrain_ws/README.md#creating-a-custom-robot-package)的 ROS 2 Humble 机器人
- **参考硬件：** 搭载 JetPack 6.2 的 NVIDIA Jetson Orin Nano（也兼容 Orin AGX）和两台 Intel RealSense D435i 摄像头



<h2 align="center">✨ 功能亮点</h2>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/dashboard_fleet.gif" alt="仪表板和车队控制" width="400"><br>
      <h3>仪表板和车队控制</h3>
      <p>仪表盘展示车队状态、使用统计和其他部分的快捷入口；在车队页面中连接、切换和添加机器人</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/cockpit.gif" alt="CockPit" width="400"><br>
      <h3>CockPit</h3>
      <p>开箱即用的控制页面，包含前/后摄像头（2D、深度和 3D）、3D 模型、地图和导航，以及快捷控制</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/my_ui.gif" alt="我的界面" width="400"><br>
      <h3>我的界面</h3>
      <p>用摄像头、地图、3D 模型、摇杆、按钮和机器人数据等小组件搭建自己的面板，可随意拖动和调整大小</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/waypoints.gif" alt="Waypoint 路线" width="400"><br>
      <h3>Waypoint 路线</h3>
      <p>在地图上点击创建路线，让机器人自主执行，还可保存地点和路径</p>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../images/gifs/botbrain.gif" alt="BotBrain 监控" width="400"><br>
      <h3>BotBrain 监控</h3>
      <p>监控 Jetson：CPU/GPU/RAM、温度、功耗和存储，带诊断信息的状态机节点，以及 Wi-Fi 连接</p>
    </td>
    <td align="center" width="50%">
      <img src="../images/gifs/settings.gif" alt="设置" width="400"><br>
      <h3>设置</h3>
      <p>选择语言、主题颜色和速度档位，并配置 AI 和手柄映射</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="../../hardware/images/assembly.gif" alt="BotBrain 组装" width="600"><br>
  <h3 align="center">开源硬件</h3>
  <p>3D 打印快速，组装简单，专为适配任何机器人而设计。
  在 30 分钟内让您的机器人用上 BotBrain。</p>
</p>

<p align="center">
  <a href="https://youtu.be/K1lyTW0uXOc"><img src="https://img.shields.io/badge/YouTube-%E7%A1%AC%E4%BB%B6%E7%BB%84%E8%A3%85%E6%8C%87%E5%8D%97-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="观看 BotBrain 硬件组装指南"></a>
</p>


## 完整功能列表

<table>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/robots.png" alt="" width="56"></p>
      <h3 align="center">多机器人支持</h3>
      <ul>
        <li><b>Unitree Go2 &amp; Go2-W</b> - 四足机器人，具备完整的硬件接口和控制</li>
        <li><b>Unitree G1</b> - 人形机器人，具备运动控制和 FSM 转换</li>
        <li><b>DirectDrive Tita</b> - 轮式双足机器人，具备完整控制</li>
        <li><b>自定义机器人</b> - 可扩展框架，可添加任何兼容 ROS2 的平台</li>
        <li><b>腿式和轮式</b> - 架构同时支持两种运动方式</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/hardware.png" alt="" width="56"></p>
      <h3 align="center">硬件和传感器</h3>
      <ul>
        <li><b>可 3D 打印外壳</b> - 卡扣式设计，配有各机器人专用的安装适配器（Go2、G1 和 Direct drive Tita）</li>
        <li><b>Intel RealSense D435i</b> - 双摄像头支持，用于画面查看和 SLAM/导航</li>
        <li><b>IMU 和里程计</b> - 所有支持平台的实时位姿估计</li>
        <li><b>电池监控</b> - 电量、电压、电流和低电量警报</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/ai.png" alt="" width="56"></p>
      <h3 align="center">AI 和感知</h3>
      <ul>
        <li><b>YOLO26 目标检测</b> - 80 多个类别，TensorRT 优化，在 BotBrain 上实时跟踪</li>
        <li><b>检测历史</b> - 一个页面，展示 YOLO 的检测结果以及每次检测的图像</li>
        <li><b>AI 聊天智能体</b> - 用自然语言与机器人对话；智能体使用您的 Anthropic、OpenAI 或 Gemini 密钥来查询和指挥机器人</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/navigation.png" alt="" width="56"></p>
      <h3 align="center">自主导航</h3>
      <ul>
        <li><b>RTABMap SLAM</b> - 使用一台或两台 RealSense D435i 摄像头进行视觉建图，G1 上则使用 Livox MID360 激光雷达</li>
        <li><b>Nav2 集成</b> - 路径规划、动态避障、恢复行为</li>
        <li><b>任务规划</b> - 创建并执行多航点自主巡逻</li>
        <li><b>点击导航</b> - 直接在地图界面上设置目标</li>
        <li><b>地图管理</b> - 建图、继续之前的建图、保存、加载、设置默认地图和初始位置，以及评估地图质量</li>
        <li><b>地图编辑</b> - 在浏览器中清理地图并写回机器人，保留一级备份以便回滚</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/orchestration.png" alt="" width="56"></p>
      <h3 align="center">系统编排</h3>
      <ul>
        <li><b>生命周期管理</b> - 按依赖顺序协调节点的启动/关闭</li>
        <li><b>状态机</b> - 系统状态，带自动开启/关闭</li>
        <li><b>基于优先级的速度控制</b> - 按优先级仲裁命令（游戏手柄 &gt; 虚拟摇杆 &gt; 导航）</li>
        <li><b>安全开关</b> - 所有运动命令的软件安全锁</li>
        <li><b>紧急停止</b> - 全面的急停序列</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/controls.png" alt="" width="56"></p>
      <h3 align="center">控制接口</h3>
      <ul>
        <li><b>CockPit</b> - 预配置的控制页面，包含摄像头、3D 模型、地图和快捷操作</li>
        <li><b>我的界面</b> - 可自定义的仪表板，支持拖放和可调整大小的小组件</li>
        <li><b>虚拟摇杆</b> - 触摸/鼠标双摇杆控制，带速度调节</li>
        <li><b>游戏手柄支持</b> - 任何浏览器兼容的游戏手柄，按键和动作映射可自定义</li>
        <li><b>键盘控制</b> - WASD 控制</li>
        <li><b>速度配置</b> - 针对不同操作模式的多种速度预设（初学者、普通和疯狂模式）</li>
        <li><b>机器人动作</b> - 站起/趴下、坐下、手势、锁定/解锁、灯光、模式切换</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/camera.png" alt="" width="56"></p>
      <h3 align="center">摄像头和视频</h3>
      <ul>
        <li><b>多摄像头流</b> - 动态发现前置、后置和自定义摄像头话题</li>
        <li><b>浏览器录制</b> - 录制摄像头视频并保存到下载文件夹</li>
        <li><b>3D 可视化</b> - 基于 URDF 的机器人模型，叠加激光扫描和导航路径</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/monitoring.png" alt="" width="56"></p>
      <h3 align="center">系统监控</h3>
      <ul>
        <li><b>Jetson 统计</b> - 板卡型号、JetPack 版本、电源模式、运行时间</li>
        <li><b>CPU/GPU 监控</b> - 每核使用率、频率、内存、热节流</li>
        <li><b>功耗跟踪</b> - 每路供电轨的当前功率和平均功率</li>
        <li><b>温度和风扇</b> - CPU/GPU/SOC 温度及风扇状态</li>
        <li><b>存储和内存</b> - 磁盘使用警报、RAM/交换空间监控</li>
        <li><b>系统重启</b> - 从健康页面重启 BotBrain</li>
      </ul>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/network.png" alt="" width="56"></p>
      <h3 align="center">网络和车队</h3>
      <ul>
        <li><b>Wi-Fi 控制面板</b> - 网络扫描、切换和信号监控</li>
        <li><b>连接模式</b> - Wi-Fi、4G 和热点，带延迟测量</li>
        <li><b>车队</b> - 注册多台机器人，查看哪些在线并在它们之间切换</li>
        <li><b>诊断</b> - 节点健康、错误/警告日志、状态机可视化</li>
      </ul>
    </td>
    <td width="50%" valign="top">
      <p align="center"><img src="../images/features/customization.png" alt="" width="56"></p>
      <h3 align="center">自定义和用户体验</h3>
      <ul>
        <li><b>亮/暗主题</b> - 自定义强调色，偏好设置持久保存</li>
        <li><b>响应式布局</b> - 移动端、平板和桌面，支持触摸</li>
        <li><b>用户配置</b> - 主题颜色和速度配置，保存在 Supabase 中</li>
        <li><b>多语言</b> - 界面支持英语、葡萄牙语、西班牙语、法语和中文</li>
        <li><b>审计日志</b> - 涵盖 10 个类别的可搜索事件历史，支持 CSV 导出</li>
        <li><b>活动分析</b> - 使用热图和机器人利用率跟踪</li>
      </ul>
    </td>
  </tr>
</table>

## 目录

- [完整功能列表](#完整功能列表)
- [概述](#概述)
- [项目结构](#项目结构)
- [系统要求](#系统要求)
- [安装](#安装)
  - [硬件设置](#1-硬件设置)
  - [软件设置](#2-软件设置)
  - [重启之后](#3-重启之后)
- [前端开发](#前端开发)
- [配置](#配置)
- [开发](#开发)
- [卸载与重置](#卸载与重置)
- [自定义机器人](#添加其他机器人支持--自定义机器人)
- [故障排除](#故障排除)
- [贡献](#贡献)
- [关于 BotBot](#关于-botbot)
- [BotBrain Pro](#botbrain-pro)
- [安全](#安全)
- [第三方库](#第三方库)
- [许可证](#许可证)

## 概述

BotBrain 由三个主要组件组成：

### 硬件
一个可 3D 打印的外壳，带有内部支架，设计用于容纳一块 NVIDIA Jetson 板和两台 Intel RealSense D435i 摄像头。模块化设计让您无需定制加工即可将 BotBrain 连接到多种机器人平台。

### 前端
一个基于 React 19 和 TypeScript 构建的 Next.js 15 Web 仪表板。它提供实时机器人控制、摄像头流、地图可视化、任务规划、系统监控和车队管理——所有这些都可以从您网络中的任何浏览器访问。

### 机器人（ROS2 工作空间）
一组 ROS2 Humble 包，负责：
- **启动和编排**（`bot_bringup`）- 系统的启动与协调
- **定位**（`bot_localization`）- 基于 RTABMap 的 SLAM，用于建图和定位
- **导航**（`bot_navigation`）- Nav2 集成，用于自主移动
- **感知**（`bot_yolo`）- YOLO26 目标检测
- **机器人驱动** - 针对 Unitree Go2、Go2-W 和 G1、DirectDrive Tita 以及自定义机器人的平台专用包

<p align="center">
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-%E5%8A%A0%E5%85%A5%E7%A4%BE%E5%8C%BA-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="加入我们的 Discord 服务器，讨论 BotBrain 和机器人技术"></a>
</p>

---

## 项目结构

```
BotBrain/
├── docker-compose.yaml # 所有 ROS 节点组 + Web 服务器
├── frontend/          # Next.js 15 Web 仪表板（React 19、TypeScript）
├── botbrain_ws/       # ROS 2 Humble 工作空间
│   ├── robot_config.yaml         # 由安装程序创建：机器人型号、接口、摄像头、Wi-Fi
│   └── src/
│       ├── bot_bringup/          # 主启动和系统编排
│       ├── bot_custom_interfaces/# 自定义 ROS 2 消息、服务和动作
│       ├── bot_jetson_stats/     # Jetson 硬件监控
│       ├── bot_localization/     # RTABMap SLAM
│       ├── bot_navigation/       # Nav2 自主导航
│       ├── bot_state_machine/    # 生命周期和状态管理
│       ├── bot_yolo/             # YOLO26 目标检测
│       ├── g1_pkg/               # Unitree G1 支持
│       ├── go2_pkg/              # Unitree Go2 支持
│       ├── go2w_pkg/             # Unitree Go2W 支持
│       └── tita_pkg/             # DirectDrive Tita 机器人支持
├── supabase/          # 自托管 Supabase 栈（数据库、存储和 API）
├── utils/             # get-botbrain.sh、install.sh、link_robot.sh；systemd/（unit）和 templates/（配置模板）
├── hardware/          # 可 3D 打印外壳（STL/STEP/3MF）
└── docs/              # 文档
```

URDF/XACRO 模型位于各个机器人包（`{robot_model}_pkg`）内部，
而不在一个共享的描述包中。

---

## 系统要求

<table>
  <tr>
    <th>硬件</th>
    <th>软件</th>
  </tr>
  <tr>
    <td valign="top">

| 组件 | 要求 |
|-----------|-------------|
| **计算** | NVIDIA Jetson Orin Nano（也兼容 Orin AGX） |
| **摄像头** | 2x Intel RealSense D435i |
| **机器人** | ROS2 Humble 机器人或 Unitree Go2 和 Go2-W、Unitree G1、Direct Drive Tita，或[自定义机器人](../../botbrain_ws/README.md#creating-a-custom-robot-package) |
| **网络** | 以太网或 WiFi 连接 |

</td>
    <td valign="top">

| 组件 | 要求 |
|-----------|-------------|
| **操作系统** | 推荐 JetPack 6.2（Ubuntu 22.04） |
| **容器** | Docker & Docker Compose，并启用 NVIDIA 运行时（JetPack 自带的 NVIDIA Container Toolkit） |
| **Node.js** | v20+（仅用于本地前端开发） |

</td>
  </tr>
</table>

---

## 安装

BotBrain 有两个主要组成部分：**硬件**（3D 打印外壳和内部组件）和**软件**（前端 Web 应用和 ROS2 工作空间）。

### 1. 硬件设置

3D 打印外壳并组装电子元件。

**主要部件：** 3D 打印机、PLA 耗材、NVIDIA Jetson、2x RealSense D435i、电压转换器。

> **[硬件组装指南](hardware/README_zh.md)** - 关于如何构建 BotBrain 的详细说明
>
> **[完整组装视频](https://youtu.be/K1lyTW0uXOc)** - BotBrain 组装过程的完整分步视频教程

### 2. 软件设置

> **[安装指南](../installation-guide.md)** - 第一次使用 BotBrain？本指南逐一讲解安装程序的每个界面，说明每个字段在问什么、在哪里找到答案，并列出最常见的错误及其解决方法。下面两种安装方式打开的是同一个向导。

**操作系统：**
- **NVIDIA JetPack 6.2**（推荐）
- 其他 Linux 发行版或许可以运行，但不受官方支持

#### 快速安装（推荐）

在机器人的计算机上运行这一条命令：

```bash
curl -fsSL https://raw.githubusercontent.com/botbotrobotics/BotBrain/main/utils/get-botbrain.sh | bash
```

它首先安装基础依赖和 Docker（含 NVIDIA 运行时），然后克隆 BotBrain 仓库（到 `~/BotBrain`），
并打开交互式配置向导，您在其中选择机器人型号、Wi-Fi 网络、后端和摄像头（网络接口会被自动检测）。确认之后，
它会下载容器镜像、安装 systemd 服务、为 Web 仪表板搭建一个本地
[Supabase](https://supabase.com/docs/guides/self-hosting) 后端（所有密钥和密码
均自动生成），并编译 ROS 工作空间和前端。

选项：`--dir <路径>` 安装到其他位置，`--branch <名称>` 使用其他分支，
`--no-run` 只下载而不打开向导。

向导完成后，重启系统：

```bash
sudo reboot
```

#### 手动安装（备选）

如果您希望逐步检查每个环节：

1. 安装 Docker Engine + compose 插件 —— 参阅
   [官方 Docker 安装指南](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository)
   和[安装后步骤](https://docs.docker.com/engine/install/linux-postinstall/)，
   以便无需 sudo 运行 Docker。然后在 Docker 中注册容器所使用的 NVIDIA 运行时：

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

2. 克隆仓库并运行安装程序：

```bash
git clone https://github.com/botbotrobotics/BotBrain.git
cd BotBrain
sudo ./utils/install.sh
```

   这会打开与快速安装相同的配置向导 —— 每个界面的分步说明请参阅
   [安装指南](../installation-guide.md)。

3. 重启系统：

```bash
sudo reboot
```

> ⚠️ **警告**
>
> **每台机器只能有一份安装。** 两种方式写入的是同样的 systemd unit，
> 且容器名称是固定的，因此同一块板子上的第二个 checkout 会取代第一个，
> 而不是与它并行运行。在另一个目录重新安装会把 `botbrain.service`、
> `web_server.service`、`supabase.service`、`clock_guard.service` 和
> `clock_save.service` 重新指向新位置，而数据库
> （checkout 内部的一个 bind mount）会被一个空库替换。要迁移安装，
> 请先卸载 —— 参阅[卸载与重置](#卸载与重置)。

#### 关于 Supabase 后端

Web 仪表板使用 Supabase 作为数据库和文件存储。安装程序会自动搭建一个
**本地自托管**实例 —— 不需要任何云端账号。它作为 `supabase.service` 运行，
与其他 BotBrain 服务并列：

```bash
sudo systemctl start|stop supabase.service   # 管理后端
sh supabase/run.sh secrets                   # 查看生成的密钥/密码
```

> **[supabase/README.md](../../supabase/README.md)** - 详细信息、维护与重置说明

> 🛑 **注意**
>
> **无需登录。** 仪表板以单个本地用户的身份运行，没有密码，因此 anon key
> 可以完全访问数据库。请将机器人保持在可信网络中，并且绝不要把 Supabase 的端口
> 暴露到互联网上 —— 参阅[安全模型](../../supabase/README.md#security-model-one-local-user-no-rls)。

### 3. 重启之后

无论采用哪种方式，系统现在都会在每次启动时自动拉起所有 ROS2 节点、Web 服务器
和 Supabase 的 Docker 容器。

#### 访问 Web 界面

| 访问方式 | URL |
|---------------|-----|
| 同一台计算机 | `http://localhost` |
| 网络访问 | `http://<JETSON_IP>` |

查找您的 Jetson 的 IP 地址：
```bash
hostname -I
```

> ℹ️ **说明**
>
> 请确保两台设备在同一网络中，且端口 80 未被防火墙阻止。


#### 机器人绑定

无需创建账号：仪表板以单个本地用户的身份运行。安装后的第一次启动时，机器人会
自动出现在仪表板的 **车队** 页面上，以其型号命名，可从网络中的任何设备连接。在同一次启动中，它还会
自行签发 bot_yolo 用来上传检测结果的密钥，并将其写入 `.env` 中一个受管理的区块
（该文件已被 gitignore，永远不会被提交 —— 您自己在此文件中设置的值会被保留）。
它可以自愈：重置数据库后，下一次启动会签发一个新的密钥。

若要立即绑定，无需等待重启：

```bash
sudo ./utils/link_robot.sh
```

在绑定完成之前，YOLO 正常工作，只是不上传任何内容。用以下命令确认：

```bash
docker logs yolo 2>&1 | grep "Supabase configured"
```

---

## 前端开发

仪表板位于 `frontend/`（Next.js 15）。开发服务器需要一个**在同一台机器上**响应的 BotBrain Supabase 后端：在浏览器中，Supabase URL 的主机名总是会被替换为地址栏中的主机名，只有端口来自配置。

### 在机器人上

`web_server_dev` 服务以与生产仪表板相同的根目录 `.env`、在同一端口上运行 `npm run dev`：

```bash
sudo systemctl stop web_server.service   # 释放仪表板端口
docker compose up web_server_dev
```

它写入的是与生产构建相同的 `frontend/.next`。要回到正常的仪表板，请先重新构建，再重新启动服务：

```bash
docker compose up web_server_builder
sudo systemctl start web_server.service
```

### 在您自己的机器上

在本地启动后端（[supabase/README.md](../../supabase/README.md#setup)），然后：

```bash
cd frontend
cp .env.example .env.local   # URL 和 anon key：在仓库根目录运行 `sh supabase/run.sh secrets`
npm install
npm run dev
```

变量说明就写在 `frontend/.env.example` 文件本身中。`.env.local` 只适用于这种情况：容器化的仪表板会忽略它，而读取由 `utils/install.sh` 生成的根目录 `.env`。

提交 PR 之前，请运行 `npm run lint` 和 `npm run build`。

---

## 配置

### 机器人配置

安装程序会根据模板 [`utils/templates/robot_config.yaml`](../../utils/templates/robot_config.yaml) 创建并填写 `botbrain_ws/robot_config.yaml`；之后如需更改，直接编辑它：

```yaml
robot_configuration:
  robot_model: ""                  # go2、go2w、g1、tita 或您的自定义包名称
  serial_number: ""                # 此 BotBrain 的标识符（可选）
  network_interface: ""            # 连接机器人的接口：获得静态 IP，并由 DDS 使用
  tita_namespace: ""               # 仅用于 Tita
  wifi_interface: ""               # 由仪表板 Wi-Fi 面板控制的 Wi-Fi 接口
  wifi_ssid: ""
  wifi_password: ""
  default_map: "dummy.db"          # 启动时加载的地图，位于 {robot_model}_pkg/maps/
  camera_serial_number:
    front: ''                      # 前置摄像头序列号（留空 = 摄像头关闭）
    back: ''                       # 后置摄像头序列号
```

编辑后重启整个栈：`sudo systemctl restart botbrain.service`。如果更改了
`network_interface`，还要相应调整 `botbrain_ws/cyclonedds_config.xml`，
安装程序是根据它生成该文件的。

### 摄像头配置

**go2 / go2w** —— 摄像头序列号位于工作空间的 `robot_config.yaml` 中的 `camera_serial_number`（`front`/`back`）下；仅当序列号存在时才会启动对应摄像头。安装变换（TF）是机器人描述（`{robot_model}_pkg` xacro/urdf）中的固定关节。

**tita** —— 与上面相同：序列号写在 `robot_config.yaml` 中。Tita 的 costmap
由 `front_camera/scan` 和 `back_camera/scan` 构建，因此它的摄像头是主要的
障碍物传感器，而不是可有可无的配件。

**g1** —— 摄像头是**可选的，默认不启用**。G1 依靠 MID360 激光雷达建图和导航，
因此任何摄像头都不参与建图或导航，只用于在仪表板中查看画面。我们推荐使用机器人
头部的摄像头：把它从 G1 的 Jetson 上拔下，接到 BotBrain Jetson 的 USB-C 接口，并把
它的序列号填入 `front`。BotBrain 最多启用两台摄像头（`front` 和 `back`），因此头部
摄像头会占用其中一个位置。

`botbrain_ws/src/g1_pkg/xacro/robot.xacro` 中被注释掉的 `d435_joint` 关节是头部摄像头
的变换，在躯干上测得。

查找您的摄像头序列号：
```bash
rs-enumerate-devices | grep "Serial Number"
```

---

## 开发

### 管理服务

BotBrain 以三个 systemd unit 运行，它们是启动和停止整个栈的受支持方式：

```bash
sudo systemctl restart botbrain.service     # 所有 ROS 节点容器
sudo systemctl restart supabase.service     # 数据库、认证、存储
sudo systemctl status botbrain.service      # 是否在运行？
journalctl -u botbrain.service -b           # 本次启动的日志
```

### 代码改动后重新构建

colcon 的 install space 是一份**拷贝**，不是符号链接。您在 `botbrain_ws/src/`
中编辑的任何内容，在重新构建并重启承载这些节点的容器之前，都不会影响正在运行的
节点：

```bash
# 单个包（bot_yolo 请用 yolo_base 代替 base）
docker compose run --rm --no-deps base bash -lc "colcon build --packages-select <pkg>"

# 全部构建，与安装程序的做法一致
docker compose up builder_base builder_yolo

# 然后重启机器人栈，让节点加载新的构建
sudo systemctl restart botbrain.service
```

改动 `bot_custom_interfaces` 会产生连锁反应：所有依赖它的包都必须重新构建，
因此这种情况下请运行完整的 `builder_base`。
如果您**删除**了某个消息或服务，请先删除该包的构建产物。
增量构建会保留被删除类型的生成代码，从而破坏所有 Python 节点的 Python
type support：

```bash
docker compose run --rm --no-deps base bash -lc "rm -rf /botbrain_ws/build/bot_custom_interfaces /botbrain_ws/install/bot_custom_interfaces"
```

前端遵循同样的规则 —— 生产容器提供的是一个构建产物，所以修改 `frontend/` 之后
要重新构建并重新创建服务器：

```bash
docker compose up web_server_builder
docker compose up -d --force-recreate web_server_prod
```

### 开发容器

`docker-compose.yaml` 提供了两个一次性 shell，它们挂载工作空间并加入同一个 DDS
网络，便于手动运行节点：

```bash
# ROS 基础镜像
docker compose up dev -d
docker compose exec dev bash

# YOLO 镜像（TensorRT、ultralytics）
docker compose up dev_yolo -d
docker compose exec dev_yolo bash
```

这些容器只打开一个 shell，可以与整个栈同时运行。如果您要手动启动一个栈已经在
运行的节点（相同的节点名称，或同一台摄像头），请先停止整个栈
（`sudo systemctl stop botbrain.service`），以免两者争夺该节点。

---

## 卸载与重置

要移除 BotBrain，或将安装迁移到另一个目录：

```bash
# 1. 停止并禁用服务
sudo systemctl disable --now botbrain.service web_server.service supabase.service \
    clock_guard.service clock_save.timer
sudo rm /etc/systemd/system/{botbrain,web_server,supabase,clock_guard,clock_save}.service \
    /etc/systemd/system/clock_save.timer
sudo systemctl daemon-reload
sudo systemctl start systemd-timesyncd        # clock guard 每次启动都会停止它
sudo rm -rf /var/lib/botbrain                 # clock guard 保存的最后时间

# 2. 移除容器（在安装目录中执行）
docker compose down --remove-orphans
(cd supabase && docker compose down)

# 3. 可选：删除数据库和约 55 GB 的镜像
sudo rm -rf supabase/volumes/db/data          # 删除所有数据
docker image rm botbotrobotics/botbrain:base botbotrobotics/botbrain:yolo
```

若只想重置后端而保留安装，请参阅
[supabase/README.md](../../supabase/README.md#resetting)。删除数据库后，
下一次启动会自动签发新的机器人密钥。

---

## 添加其他机器人支持 / 自定义机器人

要为 BotBrain 添加新机器人平台的支持：

1. **后端/ROS2 栈**：按照完整的[创建自定义机器人包](../../botbrain_ws/README.md#creating-a-custom-robot-package)指南操作
2. **前端**：机器人配置文件（profile）就是代码。创建 `frontend/src/config/robot-profiles/profiles/<id>.ts`，在（同一文件夹中的）`index.ts` 和 `model-slug-map.ts` 中注册它，把 URDF 和网格文件放到 `frontend/public/robot-models/<名称>/`，并在 `frontend/src/components/robot-3d-viewer.tsx` 中加入该模型

---

## 故障排除

### WebSocket 连接失败
rosbridge 运行在自己的容器中，而不在 `bringup` 内部。
- 确认容器已启动：`docker compose ps rosbridge`
- 查看它的日志：`docker compose logs -f rosbridge`
- 确认节点正在运行：`docker compose exec rosbridge bash -lc "ros2 node list | grep rosbridge"`
- 检查防火墙是否允许端口 9090：`sudo ufw allow 9090`
- 确保界面中机器人连接设置里的 IP 正确

### 未检测到摄像头
- 列出已连接的摄像头：`rs-enumerate-devices`
- 检查 USB 连接，并确保摄像头已通电
- 检查 `robot_config.yaml` 中 `camera_serial_number` 下的摄像头序列号（适用于所有型号）
- 检查 USB 权限：`sudo usermod -a -G video $USER`

### Docker 问题
- 确保 Docker 无需 sudo 即可运行（参见安装说明）
- 确认 NVIDIA runtime 已注册 —— `docker-compose.yaml` 中的每个服务都
  需要 `runtime: nvidia`：
  ```bash
  docker info --format '{{json .Runtimes}}' | grep -o nvidia
  ```
  Jetson 上没有 `nvidia-smi`；请在主机上使用 `jtop` 或 `tegrastats`
  查看 GPU 情况。
- 查看容器日志：`docker compose logs -f bringup`

### 重新创建容器后节点无法启动
BotBrain 的大多数节点都是 ROS 2 的 **LifecycleNode**，没有任何东西会自动让它们
完成状态转换 —— 由 `bot_state_machine` 根据仪表板的命令驱动它们。新重建的容器会
停留在 `unconfigured` 状态，直到有人将其激活；而一个卡住的节点会阻塞所有依赖它的
东西。

```bash
ros2 lifecycle get /<节点名称>            # 查看当前状态
ros2 lifecycle set /<节点名称> configure  # 手动进行状态转换
```

仪表板的 Health 页面可以显示并控制整条链路。

### 我对 ROS 包的修改没有生效
colcon 的 install space 是一份**拷贝**，不是符号链接：编辑 `botbrain_ws/src/`
中的任何内容，在您重新构建之前都不会改变任何东西。参阅
[代码改动后重新构建](#代码改动后重新构建)。

### 前端无法加载
- 检查 Supabase 的 URL 和 anon key。对于容器化的仪表板，它们位于**仓库根目录**的
  `.env` 中；使用 `npm run dev` 时，则位于
  `frontend/.env.local`
- 检查浏览器控制台是否有错误
- 如果使用 `npm run dev`，请确认 Node.js 为 v20 或更高版本：`node --version`

### 机器人不移动
- 检查 twist_mux 是否正在发布：`docker compose exec bringup bash -lc "ros2 topic echo /cmd_vel_out"`
- 确认机器人硬件接口处于活动状态：`docker compose exec bringup bash -lc "ros2 lifecycle get /robot_node"`
- 检查界面中的紧急停止是否已触发

### 需要更多帮助？
加入我们的 [Discord 社区](https://discord.gg/CrTbJzxXes)，获得实时支持并与 BotBrain 社区交流讨论。

---

## 贡献

我们欢迎贡献！无论是修复 bug、添加功能、改进文档还是添加对新机器人的支持，我们都非常感谢您的帮助。如果您能让 BotBrain 变得更好或更快，欢迎带来您的贡献。

加入我们的 [Discord 服务器](https://discord.gg/CrTbJzxXes)，讨论想法、获取帮助或与其他贡献者协作。

### 开发流程

1. **Fork 仓库**
   ```bash
   # 通过 GitHub 界面进行 Fork，然后克隆您的 fork
   git clone https://github.com/<您的用户名>/BotBrain.git
   cd BotBrain
   ```

2. **创建功能分支**
   ```bash
   git checkout -b feature/your-amazing-feature
   ```

3. **进行修改**
   - 为新功能添加测试
   - 更新相关的 README 文件
   - 确保所有包都能成功编译
   - 遵循 ROS 2 编码规范

4. **全面测试**

5. **提交您的修改**
   ```bash
   git add .
   git commit -m "Add feature: brief description of changes"
   ```

6. **推送到您的 Fork**
   ```bash
   git push origin feature/your-amazing-feature
   ```

7. **提交 Pull Request**
   - 清晰描述您的修改
   - 引用任何相关的 issue
   - 对于 UI/行为方面的修改，请附上截图或视频

---

## 关于 BotBot

<p align="center">
  <a href="https://www.botbot.bot/aboutus/"><img src="../images/brand/botbot_logo.png" alt="BotBot" width="200"></a>
</p>

BotBot 让机器人成为真正能工作的系统：我们开发硬件、软件和集成方案，帮助各类组织将机器人投入实际运营。我们是一家独立的集成商，不隶属于任何制造商，在圣保罗（巴西）和里斯本（葡萄牙）设有办公室和工程团队。本仓库是 BotBrain Open Source，即免费的开源版本。面向专业用途，BotBot 提供 BotBrain Pro 以及 CamCam、配送载荷和 BotNet 等配件。

<p align="center">
  <a href="https://www.botbot.bot/"><img src="https://img.shields.io/badge/%E5%AE%98%E7%BD%91-botbot.bot-821DB7?style=for-the-badge" alt="官网"></a>
  <a href="https://www.linkedin.com/company/botbotrobotics"><img src="https://img.shields.io/badge/LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn"></a>
  <a href="https://www.youtube.com/@botbotrobotics"><img src="https://img.shields.io/badge/YouTube-FF0000?style=for-the-badge&logo=youtube&logoColor=white" alt="YouTube"></a>
  <a href="https://discord.gg/CrTbJzxXes"><img src="https://img.shields.io/badge/Discord-5865F2?style=for-the-badge&logo=discord&logoColor=white" alt="Discord"></a>
</p>

---

## BotBrain Pro

<p align="center">
  <a href="https://www.youtube.com/watch?v=RvX8-R4WAJE">
    <img src="https://img.youtube.com/vi/RvX8-R4WAJE/maxresdefault.jpg" alt="BotBrain Pro 视频" width="600">
  </a>
  <br>
  <em>▶ 在 YouTube 上观看视频</em>
</p>

最强大的 BotBrain。Pro 版能做开源版所能做的一切，并增加了团队和企业在专业部署中所需的能力：高达 275 TOPS 的边缘 AI 算力（Jetson AGX Orin 64 GB）、L2 激光雷达、两台 RealSense D455 和厘米级精度的 RTK GPS、4G/5G 连接、Wi-Fi 6 和 HaLow、iOS、Android、Windows 和 macOS 原生应用，以及定制的 AI 模型。它可搭配 CamCam（RGB + 热成像）、配送载荷和 BotNet 等载荷使用，并由 BotBot 提供配置、维护和专属支持。

<p align="center">
  <a href="https://www.botbot.bot/products/botbrain-pro/"><img src="https://img.shields.io/badge/%E4%BA%86%E8%A7%A3%E6%9B%B4%E5%A4%9A-BotBrain%20Pro-2a1745?style=for-the-badge" alt="了解更多"></a>
  <a href="https://www.botbot.bot/testdrive"><img src="https://img.shields.io/badge/%E9%A2%84%E7%BA%A6%E6%82%A8%E7%9A%84-%E8%AF%95%E9%A9%BE-8A2BE2?style=for-the-badge" alt="预约您的 试驾"></a>
</p>

---

## 安全

机器人在操作不当或开发期间可能会伤害人员和自身。请遵守以下安全实践：

- **使用物理急停按钮** - 切勿仅依赖软件停止
- **如果 API 密钥泄露，请轮换**
- **先在机器人悬空或隔离区域中测试修改**，再在人员附近操作它
- **初始测试期间与机器人保持距离**

> ⚠️ **免责声明**
>
> BotBot 对因使用本软件或硬件而导致的任何故障、事故或损坏不承担责任。用户对使用 BotBrain 的机器人的安全操作、测试和部署承担全部责任。

---

## 第三方库

请参阅 [docs/DEPENDENCIES.md](../DEPENDENCIES.md) 获取所使用的前端和 ROS 包的完整列表。

---

## 许可证

本项目使用**两种许可证**：

- **软件和文档** —— [GNU AGPL-3.0](../../LICENSE)
- **硬件** —— [CERN-OHL-S-2.0](../../hardware/LICENSE)

各部分适用哪种许可证的详细说明，请参阅 [LICENSING.md](../LICENSING.md)。

---

<p align="center">在巴西用 💜 制作</p>

<p align="right">
  <img src="../images/brand/icon.png" width="110">
</p>
